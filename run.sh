#!/bin/sh
set -e

echo "Starting Slam A1 Radar Add-on"

# 安装Python依赖
pip3 install -r /data/requirements.txt

# 复制程序到持久化存储
if [ ! -f /data/radar_app.py ]; then
    cp /radar_app.py /data/
fi

# 启动雷达程序
cd /data
exec python3 radar_app.py