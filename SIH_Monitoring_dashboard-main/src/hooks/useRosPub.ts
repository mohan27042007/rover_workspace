import { useCallback, useEffect, useRef } from 'react';
import { RosConnection, createTopic } from '../lib/ros';
import { rosConnection } from '../lib/ros';

export function useRosPub(topicName: string, messageType: string) {
  const topicRef = useRef<ROSLIB.Topic | null>(null);
  const rosRef = useRef<ROSLIB.Ros | null>(null);

  useEffect(() => {
    if (!rosConnection.isConnected()) return;

    const ros = rosConnection.getRos();
    if (!ros) return;

    rosRef.current = ros;
    topicRef.current = new ROSLIB.Topic({
      ros,
      name: topicName,
      messageType,
    });

    return () => {
      topicRef.current = null;
      rosRef.current = null;
    };
  }, [topicName, messageType]);

  const publish = useCallback((message: any) => {
    if (topicRef.current) {
      topicRef.current.publish(message);
    }
  }, []);

  return publish;
}

export function useRosConnection() {
  const [connected, setConnected] = useState(false);

  useEffect(() => {
    const unsubscribe = rosConnection.subscribe(setConnected);
    setConnected(rosConnection.isConnected());
    return unsubscribe;
  }, []);

  const connect = useCallback(async (ip?: string) => {
    await rosConnection.connect(ip);
  }, []);

  const disconnect = useCallback(() => {
    rosConnection.disconnect();
  }, []);

  return { connected, connect, disconnect, rosConnection };
}
EOF