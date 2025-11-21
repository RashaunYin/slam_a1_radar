#!/usr/bin/env python3
"""
思岚A1激光雷达Home Assistant Add-on版本
适配HASSOS环境
"""

import os
import json
import time
import math
import numpy as np
from collections import deque
import paho.mqtt.client as mqtt
import threading
import logging
import serial

# 配置日志
logging.basicConfig(
    level=logging.INFO,
    format='%(asctime)s - %(levelname)s - %(message)s'
)
logger = logging.getLogger(__name__)

class Config:
    """配置管理类"""
    
    def __init__(self):
        # 从Add-on选项读取配置
        options_file = '/data/options.json'
        if os.path.exists(options_file):
            with open(options_file) as f:
                self.options = json.load(f)
        else:
            # 默认配置
            self.options = {
                'mqtt_host': 'core-mosquitto',
                'mqtt_port': 1883,
                'mqtt_username': '',
                'mqtt_password': '',
                'radar_port': '/dev/ttyUSB0',
                'radar_baudrate': 115200
            }
    
    def get(self, key, default=None):
        return self.options.get(key, default)

class SlamA1Lidar:
    """思岚A1激光雷达控制类"""
    
    def __init__(self, config):
        self.config = config
        self.port = config.get('radar_port', '/dev/ttyUSB0')
        self.baudrate = config.get('radar_baudrate', 115200)
        self.serial_conn = None
        self.is_scanning = False
        
    def connect(self) -> bool:
        """连接雷达设备"""
        try:
            # 等待设备就绪
            max_retries = 10
            for i in range(max_retries):
                try:
                    self.serial_conn = serial.Serial(
                        port=self.port,
                        baudrate=self.baudrate,
                        parity=serial.PARITY_NONE,
                        stopbits=serial.STOPBITS_ONE,
                        bytesize=serial.EIGHTBITS,
                        timeout=1
                    )
                    if self.serial_conn.is_open:
                        logger.info(f"成功连接到雷达设备: {self.port}")
                        self._start_scan()
                        return True
                except Exception as e:
                    if i == max_retries - 1:
                        raise e
                    logger.warning(f"连接雷达失败，重试 {i+1}/{max_retries}: {e}")
                    time.sleep(2)
                    
        except Exception as e:
            logger.error(f"连接雷达失败: {e}")
        return False
    
    def _start_scan(self):
        """开始扫描"""
        try:
            # 思岚A1启动扫描命令
            start_cmd = bytes([0xA5, 0x60])
            self.serial_conn.write(start_cmd)
            self.is_scanning = True
            logger.info("雷达扫描已启动")
        except Exception as e:
            logger.error(f"启动扫描失败: {e}")
    
    def get_scan_data(self) -> list:
        """获取模拟扫描数据（实际实现需要根据A1协议）"""
        # 这里提供模拟数据，实际使用时需要根据思岚A1协议实现真实的数据解析
        points = []
        
        try:
            if self.serial_conn and self.serial_conn.in_waiting > 0:
                # 读取并解析真实数据
                data = self.serial_conn.read(self.serial_conn.in_waiting)
                points = self._parse_real_data(data)
            else:
                # 生成模拟数据用于测试
                points = self._generate_test_data()
                
        except Exception as e:
            logger.error(f"获取雷达数据失败: {e}")
            points = self._generate_test_data()
            
        return points
    
    def _parse_real_data(self, data: bytes) -> list:
        """解析真实雷达数据（需要根据A1协议文档实现）"""
        points = []
        # 这里需要根据思岚A1的实际通信协议实现
        # 简化实现：生成模拟点
        for i in range(0, 360, 10):
            angle = i
            distance = 1.0 + 0.5 * math.sin(math.radians(i * 5))
            points.append((angle, distance))
        return points
    
    def _generate_test_data(self) -> list:
        """生成测试数据"""
        points = []
        for i in range(0, 360, 10):
            angle = i
            # 模拟一个移动的目标
            base_distance = 2.0
            movement = 0.5 * math.sin(time.time() + math.radians(i))
            distance = base_distance + movement
            points.append((angle, distance))
        return points
    
    def disconnect(self):
        """断开雷达连接"""
        if self.serial_conn and self.serial_conn.is_open:
            try:
                stop_cmd = bytes([0xA5, 0x65])
                self.serial_conn.write(stop_cmd)
                self.serial_conn.close()
                logger.info("雷达已断开连接")
            except Exception as e:
                logger.error(f"断开雷达连接失败: {e}")

class SimpleCluster:
    """简化的聚类算法（避免scikit-learn依赖）"""
    
    @staticmethod
    def cluster_points(points: list, max_distance: float = 0.3) -> list:
        """基于距离的简单聚类"""
        if not points:
            return []
            
        clusters = []
        used_indices = set()
        
        for i, (angle1, dist1) in enumerate(points):
            if i in used_indices:
                continue
                
            cluster = [points[i]]
            used_indices.add(i)
            
            for j, (angle2, dist2) in enumerate(points[i+1:], i+1):
                if j in used_indices:
                    continue
                    
                # 计算两点之间的距离（简化版）
                dist = abs(dist1 - dist2)
                if dist < max_distance:
                    cluster.append(points[j])
                    used_indices.add(j)
            
            if len(cluster) >= 3:  # 至少3个点才认为是有效目标
                clusters.append(cluster)
                
        return clusters

class OccupancyDetector:
    """人员检测器"""
    
    def __init__(self):
        # 区域定义 (x1, y1, x2, y2)
        self.regions = {
            'living_room': [(-3, -3, 3, 0)],
            'kitchen': [(-3, 0, 0, 3)],
            'bedroom': [(0, 0, 3, 3)],
            'entrance': [(-1, -4, 1, -3)]
        }
        
        # 区域状态跟踪
        self.region_states = {region: False for region in self.regions}
        self.region_history = {region: deque(maxlen=5) for region in self.regions}
        
    def polar_to_cartesian(self, angle_deg: float, distance: float) -> tuple:
        """极坐标转直角坐标"""
        angle_rad = math.radians(angle_deg)
        x = distance * math.cos(angle_rad)
        y = distance * math.sin(angle_rad)
        return (x, y)
    
    def is_point_in_region(self, point: tuple, region: list) -> bool:
        """判断点是否在区域内"""
        x, y = point
        x1, y1, x2, y2 = region
        return x1 <= x <= x2 and y1 <= y <= y2
    
    def detect_occupancy(self, clusters: list) -> dict:
        """检测区域占用状态"""
        # 计算聚类中心
        cluster_centers = []
        for cluster in clusters:
            cartesian_points = []
            for angle, dist in cluster:
                x, y = self.polar_to_cartesian(angle, dist)
                cartesian_points.append((x, y))
            
            if cartesian_points:
                center_x = np.mean([p[0] for p in cartesian_points])
                center_y = np.mean([p[1] for p in cartesian_points])
                cluster_centers.append((center_x, center_y))
        
        # 更新区域状态
        current_states = {}
        for region_name, region_bounds_list in self.regions.items():
            occupied = False
            for region_bounds in region_bounds_list:
                for center in cluster_centers:
                    if self.is_point_in_region(center, region_bounds):
                        occupied = True
                        break
                if occupied:
                    break
                    
            # 更新历史记录
            self.region_history[region_name].append(occupied)
            
            # 状态滤波（防止抖动）
            history = list(self.region_history[region_name])
            if len(history) >= 3:
                # 需要连续3次检测一致才改变状态
                if all(history[-3:]):
                    current_states[region_name] = True
                elif not any(history[-3:]):
                    current_states[region_name] = False
                else:
                    current_states[region_name] = self.region_states.get(region_name, False)
            else:
                current_states[region_name] = occupied
                
        self.region_states = current_states
        
        return {
            'regions': current_states,
            'targets_count': len(clusters),
            'targets_positions': cluster_centers
        }

class MQTTClient:
    """MQTT客户端"""
    
    def __init__(self, config):
        self.config = config
        self.host = config.get('mqtt_host', 'core-mosquitto')
        self.port = config.get('mqtt_port', 1883)
        self.username = config.get('mqtt_username')
        self.password = config.get('mqtt_password')
        self.client = None
        self.connected = False
        
    def connect(self) -> bool:
        """连接MQTT代理"""
        try:
            self.client = mqtt.Client()
            if self.username and self.password:
                self.client.username_pw_set(self.username, self.password)
                
            self.client.on_connect = self._on_connect
            self.client.on_disconnect = self._on_disconnect
            
            self.client.connect(self.host, self.port, 60)
            self.client.loop_start()
            
            # 等待连接建立
            for i in range(10):
                if self.connected:
                    return True
                time.sleep(0.5)
                    
            return self.connected
            
        except Exception as e:
            logger.error(f"连接MQTT失败: {e}")
            return False
    
    def _on_connect(self, client, userdata, flags, rc):
        """MQTT连接回调"""
        if rc == 0:
            self.connected = True
            logger.info("成功连接到MQTT代理")
        else:
            self.connected = False
            logger.error(f"MQTT连接失败，错误码: {rc}")
    
    def _on_disconnect(self, client, userdata, rc):
        """MQTT断开连接回调"""
        self.connected = False
        logger.warning("MQTT连接已断开")
    
    def publish(self, topic: str, payload, retain: bool = False):
        """发布MQTT消息"""
        if self.connected and self.client:
            try:
                if not isinstance(payload, str):
                    payload = json.dumps(payload)
                self.client.publish(topic, payload, retain=retain)
            except Exception as e:
                logger.error(f"发布MQTT消息失败: {e}")
    
    def disconnect(self):
        """断开MQTT连接"""
        if self.client:
            self.client.loop_stop()
            self.client.disconnect()

class RadarApplication:
    """雷达主应用程序"""
    
    def __init__(self, config):
        self.config = config
        self.lidar = SlamA1Lidar(config)
        self.detector = OccupancyDetector()
        self.mqtt_client = MQTTClient(config)
        self.running = False
        self.scan_thread = None
        
        # MQTT主题配置
        self.mqtt_config = {
            'base_topic': 'home/radar',
            'occupancy_topic': 'home/radar/occupancy',
            'sensor_topic': 'home/radar/sensor',
        }
        
    def setup_mqtt_discovery(self):
        """设置Home Assistant自动发现"""
        for region_name in self.detector.regions.keys():
            config = {
                "name": f"Radar {region_name.replace('_', ' ').title()} Occupancy",
                "state_topic": f"{self.mqtt_config['occupancy_topic']}/{region_name}",
                "device_class": "occupancy",
                "payload_on": "ON",
                "payload_off": "OFF",
                "unique_id": f"radar_occupancy_{region_name}",
                "device": {
                    "identifiers": ["slam_a1_radar"],
                    "name": "Slam A1 Radar",
                    "manufacturer": "Slamtec",
                    "model": "A1"
                }
            }
            
            topic = f"homeassistant/binary_sensor/radar_{region_name}/config"
            self.mqtt_client.publish(topic, config, retain=True)
        
        logger.info("MQTT自动发现配置已发布")
    
    def scan_loop(self):
        """雷达扫描循环"""
        scan_count = 0
        last_status_publish = 0
        
        while self.running:
            try:
                # 获取雷达数据
                points = self.lidar.get_scan_data()
                
                if points:
                    # 聚类处理
                    clusters = SimpleCluster.cluster_points(points)
                    
                    # 检测占用状态
                    occupancy_data = self.detector.detect_occupancy(clusters)
                    
                    # 发布区域状态
                    for region_name, occupied in occupancy_data['regions'].items():
                        topic = f"{self.mqtt_config['occupancy_topic']}/{region_name}"
                        state = "ON" if occupied else "OFF"
                        self.mqtt_client.publish(topic, state)
                    
                    # 定期发布传感器数据
                    current_time = time.time()
                    if current_time - last_status_publish >= 10:  # 每10秒发布一次
                        sensor_data = {
                            'targets_count': occupancy_data['targets_count'],
                            'targets_positions': occupancy_data['targets_positions'],
                            'timestamp': current_time
                        }
                        self.mqtt_client.publish(self.mqtt_config['sensor_topic'], sensor_data)
                        last_status_publish = current_time
                        
                    scan_count += 1
                    if scan_count % 20 == 0:
                        logger.info(f"扫描次数: {scan_count}, 目标数: {occupancy_data['targets_count']}")
                
                # 控制扫描频率
                time.sleep(0.1)  # 10Hz
                
            except Exception as e:
                logger.error(f"扫描循环出错: {e}")
                time.sleep(1)
    
    def start(self):
        """启动应用程序"""
        logger.info("启动雷达应用程序...")
        
        # 连接雷达
        if not self.lidar.connect():
            logger.error("无法连接雷达，应用程序退出")
            return False
        
        # 连接MQTT
        if not self.mqtt_client.connect():
            logger.error("无法连接MQTT，应用程序退出")
            self.lidar.disconnect()
            return False
        
        # 设置自动发现
        time.sleep(2)
        self.setup_mqtt_discovery()
        
        # 启动扫描线程
        self.running = True
        self.scan_thread = threading.Thread(target=self.scan_loop)
        self.scan_thread.daemon = True
        self.scan_thread.start()
        
        logger.info("雷达应用程序已启动")
        return True
    
    def stop(self):
        """停止应用程序"""
        logger.info("停止雷达应用程序...")
        self.running = False
        
        if self.scan_thread and self.scan_thread.is_alive():
            self.scan_thread.join(timeout=5)
        
        self.lidar.disconnect()
        self.mqtt_client.disconnect()
        logger.info("雷达应用程序已停止")

def main():
    """主函数"""
    config = Config()
    app = RadarApplication(config)
    
    try:
        if app.start():
            # 保持主线程运行
            while True:
                time.sleep(1)
        else:
            logger.error("应用程序启动失败")
            
    except KeyboardInterrupt:
        logger.info("接收到中断信号")
    except Exception as e:
        logger.error(f"应用程序异常: {e}")
    finally:
        app.stop()

if __name__ == "__main__":
    main()