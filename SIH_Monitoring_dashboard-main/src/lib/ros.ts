import ROSLIB from 'roslib';

const PI_IP = import.meta.env.VITE_PI_IP || '192.168.0.100';
const ROS_BRIDGE_PORT = 9090;

class RosConnection {
  private ros: ROSLIB.Ros | null = null;
  private connected: boolean = false;
  private listeners: Set<(connected: boolean) => void> = new Set();

  connect(ip?: string): Promise<void> {
    return new Promise((resolve, reject) => {
      const targetIp = ip || PI_IP;
      const url = `ws://${targetIp}:9090`;
      
      if (this.ros && this.connected) {
        resolve();
        return;
      }

      this.ros = new ROSLIB.Ros({ url });

      this.ros.on('connection', () => {
        this.connected = true;
        this.notifyListeners(true);
        console.log('ROS connected to', url);
        resolve();
      });

      this.ros.on('error', (error) => {
        console.error('ROS connection error:', error);
        this.connected = false;
        this.notifyListeners(false);
        reject(error);
      });

      this.ros.on('close', () => {
        this.connected = false;
        this.notifyListeners(false);
        console.log('ROS connection closed');
      });

      // Timeout after 10 seconds
      setTimeout(() => {
        if (!this.connected) {
          reject(new Error('Connection timeout'));
        }
      }, 10000);
    });
  }

  disconnect(): void {
    if (this.ros) {
      this.ros.close();
      this.ros = null;
      this.connected = false;
      this.notifyListeners(false);
    }
  }

  isConnected(): boolean {
    return this.connected;
  }

  getRos(): ROSLIB.Ros | null {
    return this.ros;
  }

  subscribe(listener: (connected: boolean) => void): () => void {
    this.listeners.add(listener);
    return () => this.listeners.delete(listener);
  }

  private notifyListeners(connected: boolean): void {
    this.listeners.forEach(listener => listener(connected));
  }
}

export const rosConnection = new RosConnection();

// Topic factory functions
export function createTopic<T>(ros: ROSLIB.Ros, topicName: string, messageType: string): ROSLIB.Topic {
  return new ROSLIB.Topic({
    ros,
    name: topicName,
    messageType,
  });
}

export function createParam(ros: ROSLIB.Ros, paramName: string): ROSLIB.Param {
  return new ROSLIB.Param({ ros, name: paramName });
}
EOF