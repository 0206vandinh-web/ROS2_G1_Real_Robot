#!/usr/bin/env bash
# Source only from a shell with no real NIC. Dedicated localhost-only test domain.
[[ -z ${G1_REAL_NIC:-} ]] || { echo 'Real NIC detected; use a new offline shell'; return 2; }
source "$(dirname "${BASH_SOURCE[0]}")/env_full.sh" offline || return 1
export ROS_DOMAIN_ID=89 ROS_LOCALHOST_ONLY=1
export CYCLONEDDS_URI='<CycloneDDS><Domain><General><AllowMulticast>false</AllowMulticast></General><Discovery><ParticipantIndex>auto</ParticipantIndex><MaxAutoParticipantIndex>50</MaxAutoParticipantIndex><Peers><Peer address="127.0.0.1"/></Peers></Discovery></Domain></CycloneDDS>'
unset G1_REAL_NIC
