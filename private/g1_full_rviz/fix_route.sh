#!/usr/bin/env bash
set -e

NIC=$(ip -o -4 addr show | awk '$4=="192.168.123.99/24"{print $2;exit}')

if [ -z "$NIC" ]; then
    echo "ERROR: 192.168.123.99 不存在，请恢复Windows双IP"
    exit 1
fi

for IP in 192.168.123.161 192.168.123.164; do
    sudo ip route replace "$IP/32" dev "$NIC" scope link src 192.168.123.99
    ROUTE=$(ip -4 route get "$IP")
    echo "$ROUTE"

    if [[ "$ROUTE" != *"src 192.168.123.99"* ]]; then
        echo "ERROR: 路由恢复失败"
        exit 1
    fi
done

echo "G1 NETWORK ROUTE: PASS"
