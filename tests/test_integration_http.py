import unittest
from fastapi.testclient import TestClient
from integration.g1_robot_api.api import create_app

TOKENS={'operator':'o'*40,'dispatcher':'d'*40,'observer':'r'*40}

class API(unittest.TestCase):
    def setUp(self):
        self.app=create_app(tokens=TOKENS);self.c=TestClient(self.app);self.c.__enter__();self.addCleanup(self.c.__exit__,None,None,None)
        self.s=self.c.get('/v1/status',headers=self.h()).json()['session_id']
    def h(self,who='dispatcher'):return {'Authorization':'Bearer '+TOKENS[who]}
    def post(self,path,data,who='dispatcher'):return self.c.post(path,json=data,headers=self.h(who))
    def lease(self):return self.post('/v1/lease/acquire',{'session_id':self.s,'ttl_s':20}).json()['lease_id']
    def task(self,l,kind='navigate',payload=None):return {'api_version':'1.0.0','session_id':self.s,'lease_id':l,'task_id':'task_1','task_type':kind,'payload':payload or {'map_id':'demo','map_version':'1','frame_id':'map','pose':{'x':2.,'y':2.,'yaw':0.}}}
    def test_auth(self):
        self.assertEqual(self.c.get('/v1/status').status_code,401);self.assertEqual(self.post('/v1/lease/acquire',{'session_id':self.s},'observer').status_code,403)
    def test_openapi(self):self.assertIn('/v1/tasks',self.c.get('/openapi.json').json()['paths'])
    def test_navigation_cancel(self):
        l=self.lease();q=self.task(l);r=self.post('/v1/tasks',q);self.assertEqual(r.status_code,202,r.text);self.assertEqual(self.post('/v1/tasks/task_1/command',{'session_id':self.s,'lease_id':l,'command':'cancel'}).json()['state'],'cancelled')
    def test_bad_request(self):
        l=self.lease();q=self.task(l);q['payload']['pose']['x']='2';self.assertEqual(self.post('/v1/tasks',q).status_code,422)
    def test_fault_permission(self):
        self.assertEqual(self.post('/v1/mock/event',{'session_id':self.s,'event':'disconnect'}).status_code,403);self.assertEqual(self.post('/v1/mock/event',{'session_id':self.s,'event':'disconnect'},'operator').status_code,200)
    def test_websocket(self):
        with self.c.websocket_connect('/v1/events') as ws:
            ws.send_json({'token':TOKENS['observer']});e=ws.receive_json();self.assertEqual(e['event_type'],'robot.status');self.assertFalse(e['data']['physical_motion_authorized'])
    def test_websocket_reject(self):
        from starlette.websockets import WebSocketDisconnect
        with self.assertRaises(WebSocketDisconnect):
            with self.c.websocket_connect('/v1/events') as ws:ws.send_json({'token':'bad'});ws.receive_json()
    def test_map(self):
        self.assertEqual(self.c.get('/v1/maps/demo/1',headers=self.h()).json()['width'],20)
    def test_real_readonly(self):
        with TestClient(create_app('real-readonly',TOKENS)) as c:
            s=c.get('/v1/status',headers=self.h()).json();self.assertEqual(c.post('/v1/lease/acquire',json={'session_id':s['session_id']},headers=self.h()).status_code,423)
    def test_schema_file(self):
        import json
        from pathlib import Path
        expected=json.loads(Path('interfaces/robot_api.openapi.json').read_text());actual=self.app.openapi();self.assertEqual(expected,actual)

if __name__=='__main__':unittest.main()
