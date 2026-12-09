"""A/B/C integration API. No live motion backend is enabled in this release."""
import asyncio
import json
import hmac
import os
import secrets
import time
from contextlib import asynccontextmanager, suppress
from pathlib import Path
from typing import Literal
from fastapi import FastAPI, Depends, HTTPException, WebSocket, WebSocketDisconnect
from fastapi.security import HTTPAuthorizationCredentials, HTTPBearer
from fastapi.exceptions import RequestValidationError
from fastapi.responses import JSONResponse
from pydantic import BaseModel, ConfigDict, Field
from .core import Robot, Fault, VERSION, need


class Strict(BaseModel):
    model_config = ConfigDict(extra='forbid', strict=True, allow_inf_nan=False)


class Session(Strict):
    session_id: str = Field(min_length=1, max_length=64)


class LeaseRequest(Session):
    ttl_s: float = Field(default=10., ge=2, le=30)


class Leased(Session):
    lease_id: str = Field(min_length=1, max_length=64)


class Heartbeat(Leased):
    ttl_s: float = Field(default=10., ge=2, le=30)


class Pose(Strict):
    x: float
    y: float
    yaw: float


class MapRef(Strict):
    map_id: str = Field(pattern=r'^[A-Za-z0-9_-]{1,64}$')
    map_version: str = Field(pattern=r'^[A-Za-z0-9_-]{1,64}$')
    frame_id: Literal['map'] = 'map'


class Navigate(MapRef):
    pose: Pose


class Patrol(MapRef):
    poses: list[Pose] = Field(min_length=1, max_length=100)


class Action(Strict):
    action_id: Literal['wave','greet']


class TaskRequest(Leased):
    api_version: Literal['1.0.0'] = '1.0.0'
    task_id: str = Field(pattern=r'^[A-Za-z0-9_-]{1,64}$')
    task_type: Literal['navigate','patrol','action']
    timeout_s: float = Field(default=30., ge=1, le=300)
    payload: Navigate | Patrol | Action


class TaskCommand(Leased):
    command: Literal['pause','resume','cancel']


class MapCommand(Leased):
    command: Literal['start','stop','save','load']
    map_id: str | None = None
    map_version: str | None = None


class MockEvent(Session):
    event: Literal['disconnect','obstacle','reconnect','clear']



class StatusView(BaseModel):
    api_version: str
    session_id: str
    timestamp: str
    revision: int
    mode: Literal['mock','offline','real-readonly']
    simulated: bool
    online: bool | None
    navigation_backend: str
    battery_percent: float | None
    pose: list[float] | None
    pose_frame_id: str | None
    map_id: str | None
    map_version: str | None
    mapping: bool
    active_task_id: str | None
    lease_owner: str | None
    software_lock: bool
    physical_motion_authorized: Literal[False]
    physical_stop_confirmed: Literal[False]
    fault: str | None
    sensors: dict[str,str]
    telemetry: dict | None

class TaskView(BaseModel):
    task_id: str
    task_type: Literal['navigate','patrol','action']
    owner: str
    state: Literal['running','paused','succeeded','failed','cancelled']
    progress: float
    reason: str | None
    created_at: str
    updated_at: str
    session_id: str
    simulated: Literal[True]
    physical_stop_confirmed: Literal[False]

class EventView(BaseModel):
    event_type: Literal['robot.status']
    api_version: Literal['1.0.0']
    data: StatusView

class LeaseView(BaseModel):
    session_id: str
    lease_id: str
    ttl_s: float

class MapSummary(BaseModel):
    map_id: str
    map_version: str
    frame_id: Literal['map']
    resolution_m: float
    origin: list[float]
    width: int
    height: int
    synthetic: Literal[True]

class MapView(MapSummary):
    data: list[int]


def load_tokens(path):
    p=Path(path)
    if not p.is_file(): raise RuntimeError('Run scripts/setup_integration.sh first (token file missing)')
    if p.stat().st_mode & 0o077: raise RuntimeError('Token file must be private (chmod 600)')
    return json.loads(p.read_text())


def create_app(mode='mock', tokens=None, clock=time.monotonic, telemetry_path=None, backend=None, store=None):
    if tokens is None: raise RuntimeError('Tokens required')
    if set(tokens)!={'operator','dispatcher','observer'} or len(set(tokens.values()))!=3 or any(not isinstance(t,str) or len(t)<32 for t in tokens.values()):
        raise RuntimeError('Three distinct tokens >=32 characters required')
    robot=Robot(mode,clock,backend=backend,store=store)
    def read_status():
        status=robot.status()
        # Optional local read-only diagnostic snapshot, never authorizes movement.
        if telemetry_path and mode in {'offline','real-readonly'}:
            try:
                data=json.loads(Path(telemetry_path).read_text())
                age=time.monotonic()-data['monotonic_s']
                if 0 <= age <= 2 and data['mode']==mode:
                    status['telemetry']=data
                    status['sensors']=data['sensors']
            except (OSError,ValueError,KeyError,TypeError):pass
        return status

    async def ticker():
        while True:
            robot.tick(); await asyncio.sleep(.1)

    @asynccontextmanager
    async def lifespan(app):
        task=asyncio.create_task(ticker())
        try:yield
        finally:
            task.cancel()
            with suppress(asyncio.CancelledError):await task
            with robot.lock:robot._revoke('SERVER_SHUTDOWN')

    app=FastAPI(title='G1 A Robot Integration API (candidate)',version=VERSION,lifespan=lifespan,
                description='Mock/offline business tasks only. Real-readonly mode rejects all task mutations. No physical authorization.')
    app.state.robot=robot
    bearer=HTTPBearer(auto_error=False)

    def role(token):
        if not isinstance(token,str):return None
        for name, value in tokens.items():
            if hmac.compare_digest(token.encode(),value.encode()):return name
        return None

    def user(auth: HTTPAuthorizationCredentials | None=Depends(bearer)):
        who=role(auth.credentials if auth else None)
        if who is None:raise Fault('UNAUTHORIZED','Bearer token required',401)
        return who

    def writer(who=Depends(user)):
        need(who in {'operator','dispatcher'},'FORBIDDEN','Writer role required',403);return who

    def operator(who=Depends(user)):
        need(who=='operator','FORBIDDEN','Operator role required',403);return who

    @app.exception_handler(Fault)
    async def fault_handler(request, exc):
        return JSONResponse(status_code=exc.status,content={'error':{'code':exc.code,'message':exc.message}})

    @app.exception_handler(RequestValidationError)
    async def validation_handler(request,exc):
        return JSONResponse(status_code=422,content={'error':{'code':'INVALID_REQUEST','message':'Request schema validation failed'}})

    @app.get('/health')
    def health():return {'ok':True,'api_version':VERSION,'mode':mode,'physical_motion_authorized':False}

    @app.get('/v1/status',response_model=StatusView)
    def status(who=Depends(user)):return read_status()

    @app.post('/v1/lease/acquire',response_model=LeaseView)
    def acquire(req:LeaseRequest,who=Depends(writer)):return robot.acquire(who,req.session_id,req.ttl_s)

    @app.post('/v1/lease/heartbeat',response_model=LeaseView)
    def heartbeat(req:Heartbeat,who=Depends(writer)):return robot.heartbeat(who,req.session_id,req.lease_id,req.ttl_s)

    @app.post('/v1/lease/release')
    def release(req:Leased,who=Depends(writer)):return robot.release(who,req.session_id,req.lease_id)

    @app.post('/v1/tasks',status_code=202,response_model=TaskView)
    def submit(req:TaskRequest,who=Depends(writer)):return robot.submit(who,req.model_dump())

    @app.get('/v1/tasks/{task_id}',response_model=TaskView)
    def get_task(task_id:str,who=Depends(user)):return robot.get_task(task_id)

    @app.post('/v1/tasks/{task_id}/command',response_model=TaskView)
    def command(task_id:str,req:TaskCommand,who=Depends(writer)):return robot.command(who,req.session_id,req.lease_id,task_id,req.command)

    @app.post('/v1/stop')
    def stop(req:Session,who=Depends(writer)):return robot.stop(req.session_id)

    @app.get('/v1/maps',response_model=list[MapSummary])
    def maps(who=Depends(user)):return robot.list_maps()

    @app.get('/v1/maps/{map_id}/{map_version}',response_model=MapView)
    def get_map(map_id:str,map_version:str,who=Depends(user)):return robot.get_map(map_id,map_version)

    @app.post('/v1/maps/command')
    def map_command(req:MapCommand,who=Depends(writer)):return robot.map_command(who,req.session_id,req.lease_id,req.command,req.map_id,req.map_version)

    @app.post('/v1/mock/event',response_model=StatusView)
    def event(req:MockEvent,who=Depends(operator)):return robot.simulate(req.session_id,req.event)

    @app.websocket('/v1/events')
    async def events(ws:WebSocket):
        # First JSON message authenticates; never put tokens in a URL.
        await ws.accept()
        try:
            msg=await asyncio.wait_for(ws.receive_json(),5)
            if not isinstance(msg,dict) or role(msg.get('token')) is None:
                await ws.close(code=1008);return
            while True:
                await ws.send_json({'event_type':'robot.status','api_version':VERSION,'data':read_status()})
                # Receive close promptly; no commands accepted on event socket.
                try:
                    incoming=await asyncio.wait_for(ws.receive(),1.)
                    if incoming['type']=='websocket.disconnect':return
                    await ws.close(code=1008);return
                except asyncio.TimeoutError:pass
        except (WebSocketDisconnect,asyncio.TimeoutError,ValueError,RuntimeError):
            with suppress(Exception):await ws.close(code=1008)
    return app


def main():
    import argparse
    import uvicorn
    p=argparse.ArgumentParser();p.add_argument('--mode',choices=['mock','offline','real-readonly'],default='mock');p.add_argument('--port',type=int,default=8765);p.add_argument('--tokens',default='logs/g1_api_tokens.json');p.add_argument('--telemetry',default='logs/g1_api_telemetry.json');a=p.parse_args()
    if a.mode!='real-readonly' and os.environ.get('G1_REAL_NIC'):p.error('Clear real environment; mock/offline only')
    backend=None
    if a.mode=='offline':
        if os.environ.get('ROS_LOCALHOST_ONLY')!='1' or os.environ.get('ROS_DOMAIN_ID')!='89':p.error('offline requires domain 89 and localhost-only')
        from .ros_backend import OfflineNav
        backend=OfflineNav()
    store=None
    if a.mode!='real-readonly':
        from .map_store import MapStore
        store=MapStore('logs/g1_api_maps.sqlite3',a.mode)
    uvicorn.run(create_app(a.mode,load_tokens(a.tokens),telemetry_path=a.telemetry,backend=backend,store=store),host='127.0.0.1',port=a.port,workers=1,access_log=False)

if __name__=='__main__':main()
