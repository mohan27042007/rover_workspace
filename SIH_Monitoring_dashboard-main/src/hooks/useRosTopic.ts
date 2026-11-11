import { useEffect, useState, useCallback, useRef } from 'react';
import { RosConnection, createTopic } from '../lib/ros';
import { rosConnection } from '../lib/ros';

export function useRosTopic<T>(topicName: string, messageType: string): [T | null, boolean] {
  const [data, setData] = useState<T | null>(null);
  const [connected, setConnected] = useState(false);
  const topicRef = useRef<ROSLIB.Topic | null>(null);
  const rosRef = useRef<ROSLIB.Ros | null>(null);

  useEffect(() => {
    if (!rosConnection.isConnected()) return;

    const ros = rosConnection.getRos();
    if (!ros) return;

    rosRef.current = ros;
    const topic = createTopic(ros, topicName, messageType);
    topicRef.current = topic;

    topic.subscribe((message: T) => {
      setData(message);
    });

    const unsubscribeConnection = rosConnection.subscribe(setConnected);
    setConnected(true);

    return () => {
      topic.unsubscribe();
      unsubscribeConnection();
      topicRef.current = null;
      rosRef.current = null;
    };
  }, [topicName, messageType]);

  return [data, connected];
}

export function useRosPub(topicName: string, messageType: string) {
  const topicRef = useRef<ROSLIB.Topic | null>(null);

  useEffect(() => {
    if (!rosConnection.isConnected()) return;

    const ros = rosConnection.getRos();
    if (!ros) return;

    topicRef.current = createTopic(ros, topicName, messageType);

    return () => {
      topicRef.current = null;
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