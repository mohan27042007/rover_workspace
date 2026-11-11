import React, { useState, useEffect, useCallback, useRef } from 'react';
import { useRosPub, useRosTopic, useRosConnection } from '../hooks/useRosPub';
import { rosConnection } from '../../lib/ros';

export default function Control() {
  const [cameraMode, setCameraMode] = useState('RGB');
  const [teleopMode, setTeleopMode] = useState('MANUAL');
  const [speed, setSpeed] = useState(35);
  const [waypointMode, setWaypointMode] = useState(true);
  
  
  // ROS publishers
  const publishCmdVel = useRosPub('/rover01/cmd_vel_teleop', 'geometry_msgs/msg/TwistStamped');
  const publishWaypoint = useRosPub('/rover01/waypoint', 'geometry_msgs/msg/PoseStamped');
  const publishMode = useRosPub('/rover01/mode', 'std_msgs/msg/String');
  const publishEmergencyStop = useRosPub('/emergency_stop', 'std_msgs/msg/Bool');

  const joystickRef = useRef<HTMLDivElement>(null);
  const knobRef = useRef<HTMLDivElement>(null);
  const emergencyStopRef = useRef<HTMLButtonElement>(null);
  const [joystickActive, setJoystickActive] = useState(false);
  const [joystickPos, setJoystickPos] = useState({ x: 0, y: 0 });

  // ROS connection state
  useEffect(() => {
    const unsubscribe = rosConnection.subscribe(setRosConnected);
    setRosConnected(rosConnection.isConnected());
    return unsubscribe;
  }, []);

  // Camera URLs from web_video_server
  const cameraUrls = {
    RGB: `/stream?topic=/rover01/camera/image_raw`,
    THERMAL: `/stream?topic=/rover01/thermal/image`,
    NIGHT: `/stream?topic=/rover01/nightvision/image`,
  };

  // Gas & Environment subscriptions
  const [ch4Data] = useRosTopic('/rover01/gas/ch4', 'std_msgs/msg/Float32');
  const [coData] = useRosTopic('/rover01/gas/co', 'std_msgs/msg/Float32');
  const [o2Data] = useRosTopic('/rover01/gas/o2', 'std_msgs/msg/Float32');
  const [tempData] = useRosTopic('/rover01/env/temp', 'std_msgs/msg/Float32');
  const [humidityData] = useRosTopic('/rover01/env/humidity', 'std_msgs/msg/Float32');

  // Extract values
  const ch4Value = ch4Data?.data ?? 0;
  const coValue = coData?.data ?? 0;
  const o2Value = o2Data?.data ?? 0;
  const tempValue = tempData?.data ?? 0;
  const humidityValue = humidityData?.data ?? 0;

  // Camera mode switching
  const handleCameraModeChange = (mode) => {
    setCameraMode(mode);
  };

  // Teleop mode toggle
  const handleTeleopModeChange = (mode) => {
    setTeleopMode(mode);
    publishMode({ data: mode });
  }

  // Speed slider
  const handleSpeedChange = (value) => {
    setSpeed(value);
  }

  // Waypoint mode toggle
  const handleWaypointToggle = () => {
    const newMode = !waypointMode;
    setWaypointMode(newMode);
    // Could publish waypoint command here
  }

  // Joystick handlers
  const handleJoystickStart = (e) => {
    if (teleopMode !== 'MANUAL') return;
    e.preventDefault();
    setJoystickActive(true);
    handleJoystickMove(e);
  };

  const handleJoystickMove = (e) => {
    if (!joystickActive || teleopMode !== 'MANUAL') return;
    
    const rect = joystickRef.current?.getBoundingClientRect();
    if (!rect) return;

    const clientX = 'touches' in e ? e.touches[0].clientX : e.clientX;
    const clientY = 'touches' in e ? e.touches[0].clientY : e.clientY;

    const centerX = rect.width / 2;
    const centerY = rect.height / 2;
    const maxRadius = rect.width / 2 - 30; // knob radius = 30

    let deltaX = (clientX - rect.left) - centerX;
    let deltaY = (clientY - rect.top) - centerY;

    const distance = Math.sqrt(deltaX * deltaX + deltaY * deltaY);
    if (distance > maxRadius) {
      const angle = Math.atan2(deltaY, deltaX);
      deltaX = Math.cos(angle) * maxRadius;
      deltaY = Math.sin(angle) * maxRadius;
    }

    setJoystickPos({ x: deltaX, y: deltaY });

    // Publish TwistStamped
    const linear = -(deltaY / maxRadius) * (speed / 100); // forward/back
    const angular = -(deltaX / maxRadius) * (speed / 100); // left/right

    publishCmdVel({
      header: {
        stamp: { sec: Math.floor(Date.now() / 1000), nanosec: (Date.now() % 1000) * 1e6 },
        frame_id: 'base_footprint'
      },
      twist: {
        linear: { x: linear, y: 0, z: 0 },
        angular: { x: 0, y: 0, z: angular }
      }
    });
  };

  const handleJoystickEnd = () => {
    if (!joystickActive) return;
    setJoystickActive(false);
    setJoystickPos({ x: 0, y: 0 });

    // Publish zero velocity
    publishCmdVel({
      header: {
        stamp: { sec: Math.floor(Date.now() / 1000), nanosec: (Date.now() % 1000) * 1e6 },
        frame_id: 'base_footprint'
      },
      twist: {
        linear: { x: 0, y: 0, z: 0 },
        angular: { x: 0, y: 0, z: 0 }
      }
    });
  };

  // Keyboard control for WASD
  useEffect(() => {
    const handleKeyDown = () => {
      if (teleopMode !== 'MANUAL') return;
      
      const key = e.key.toLowerCase();
      let linear = 0, angular = 0;
      const maxSpeed = speed / 100;

      switch (key) {
        case 'w': linear = maxSpeed; break;
        case 's': linear = -maxSpeed; break;
        case 'a': angular = maxSpeed; break;
        case 'd': angular = -maxSpeed; break;
        case ' ': // Space = emergency stop
          publishEmergencyStop({ data: true });
          return;
      }

      if (linear !== 0 || angular !== 0) {
        publishCmdVel({
          header: {
            stamp: { sec: Math.floor(Date.now() / 1000), nanosec: (Date.now() % 1000) * 1e6 },
            frame_id: 'base_footprint'
          },
          twist: {
            linear: { x: linear, y: 0, z: 0 },
            angular: { x: 0, y: 0, z: angular }
          }
        });
      }
    };

    const handleKeyUp = () => {
      const key = e.key.toLowerCase();
      if (['w', 'a', 's', 'd'].includes(key)) {
        publishCmdVel({
          header: {
            stamp: { sec: Math.floor(Date.now() / 1000), nanosec: (Date.now() % 1000) * 1e6 },
            frame_id: 'base_footprint'
          },
          twist: { linear: { x: 0, y: 0, z: 0 }, angular: { x: 0, y: 0, z: 0 } }
        });
      }
    };

    window.addEventListener('keydown', handleKeyDown);
    window.addEventListener('keyup', handleKeyUp);
    return () => {
      window.removeEventListener('keydown', handleKeyDown);
      window.removeEventListener('keyup', handleKeyUp);
    };

  // ROS connection status
  useEffect(() => {
    const unsubscribe = rosConnection.subscribe(setRosConnected);
    setRosConnected(rosConnection.isConnected());
    return unsubscribe;
  }, []);

  

  return (
    <div className="flex-1 flex gap-4 h-full">
      {/* Left Column: Map & Environment */}
      <div className="w-1/2 flex flex-col gap-4 h-full">
        {/* Map Panel */}
        <div className="panel flex-1 flex flex-col">
          <div className="flex justify-between items-center mb-3 shrink-0">
            <h2 className="font-mono text-sm font-bold text-brand-blue uppercase tracking-widest flex items-center gap-2">
              <span className="material-symbols-outlined text-lg">explore</span>
              Mine Map <span className="text-theme-muted text-xs font-normal ml-2">Sector 7G</span>
            </h2>
            <div className="flex gap-2 font-mono text-xs">
              <span className="px-2 py-1 bg-brand-blue/10 border border-brand-blue text-brand-blue rounded shadow-[0_0_8px_rgba(59,130,246,0.2)]">
                OCCUPANCY GRID
              </span>
            </div>
          </div>
          
          <div className="inset-panel flex-1 relative flex items-center justify-center">
            {/* Map placeholder - will be replaced with canvas */}
            <div className="absolute inset-0 w-full h-full bg-cover bg-center opacity-80" 
              style={{ backgroundImage: "url('/map.png')" }}
            ></div>
            
            {/* Map Overlays */}
            <div className="absolute top-1/2 left-1/2 transform -translate-x-1/2 -translate-y-1/2 flex items-center justify-center z-10">
              <span className="material-symbols-outlined text-brand-blue text-3xl drop-shadow-[0_0_5px_rgba(59,130,246,0.8)]">navigation</span>
              <div className="absolute w-12 h-12 rounded-full border border-brand-blue animate-ping opacity-60"></div>
            </div>
            
            <div className="absolute top-1/4 left-1/3 text-status-warning font-mono text-xs flex items-center gap-1 bg-black/80 px-2 py-1 border border-status-warning rounded backdrop-blur-sm">
              <span className="material-symbols-outlined text-sm">warning</span> WP-01
            </div>
            
            <div className="absolute bottom-1/3 right-1/4 text-brand-blue font-mono text-xs flex items-center gap-1 bg-black/80 px-2 py-1 border border-brand-blue rounded backdrop-blur-sm">
              <span className="material-symbols-outlined text-sm">place</span> WP-02
            </div>
            
            {/* Legend */}
            <div className="absolute bottom-4 left-4 bg-theme-surface/90 p-3 border border-theme-border rounded font-mono text-xs text-theme-muted flex flex-col gap-2 z-10 backdrop-blur-md shadow-lg">
              <div className="flex items-center gap-3"><span className="w-3 h-3 bg-brand-blue shadow-[0_0_5px_rgba(59,130,246,0.8)] rounded-sm"></span> Rover 01</div>
              <div className="flex items-center gap-3"><span className="w-3 h-3 border border-status-warning text-status-warning flex items-center justify-center text-[10px] rounded-sm bg-status-warning/20">!</span> Hazard</div>
              <div className="flex items-center gap-3"><span className="w-3 h-3 border border-brand-blue rounded-sm"></span> Waypoint</div>
            </div>
          </div>
        </div>

        {/* Environment Panel */}
        <div className="panel h-52 shrink-0 flex flex-col">
          <div className="flex justify-between items-center mb-4">
            <h2 className="font-mono text-xs text-theme-muted uppercase tracking-widest flex items-center gap-2">
              <span className="material-symbols-outlined text-base">air</span>
              Gas & Environment
            </h2>
            <span className="font-mono text-xs px-2 py-1 bg-status-success/10 border border-status-success text-status-success rounded uppercase tracking-wider shadow-[0_0_8px_rgba(16,185,129,0.2)]">
              RISK: NORMAL
            </span>
          </div>
          
          <div className="flex flex-col gap-3 flex-1 justify-center">
            {/* CH4 Gauge */}
            <div className="flex items-center gap-3">
              <div className="w-12 font-mono text-sm text-right text-theme-text">CH4</div>
              <div className="flex-1 h-2 inset-panel rounded-full overflow-hidden relative border-none">
                <div className="h-full bg-brand-blue shadow-[0_0_8px_rgba(59,130,246,0.6)]" style={{ width: `${Math.min(ch4Value * 100, 100)}%` }}></div>
              </div>
              <div className="w-24 font-mono text-sm text-brand-blue text-right">{ch4Value.toFixed(2)} <span className="text-xs text-theme-muted">%LEL</span></div>
            </div>
            {/* CO Gauge */}
            <div className="flex items-center gap-3">
              <div className="w-12 font-mono text-sm text-right text-theme-text">CO</div>
              <div className="flex-1 h-2 inset-panel rounded-full overflow-hidden relative border-none">
                <div className="h-full bg-status-warning shadow-[0_0_8px_rgba(245,158,11,0.6)]" style={{ width: `${Math.min(coValue / 50 * 100, 100)}%` }}></div>
              </div>
              <div className="w-24 font-mono text-sm text-status-warning text-right">{coValue.toFixed(0)} <span className="text-xs text-theme-muted">ppm</span></div>
            </div>
            {/* O2 Gauge */}
            <div className="flex items-center gap-3">
              <div className="w-12 font-mono text-sm text-right text-theme-text">O2</div>
              <div className="flex-1 h-2 inset-panel rounded-full overflow-hidden relative border-none">
                <div className="h-full bg-brand-blue shadow-[0_0_8px_rgba(59,130,246,0.6)]" style={{ width: `${Math.min(o2Value / 25 * 100, 100)}%` }}></div>
              </div>
              <div className="w-24 font-mono text-sm text-brand-blue text-right">{o2Value.toFixed(1)}<span className="text-xs text-theme-muted">%</span></div>
            </div>
            
            <div className="flex justify-between mt-3 pt-3 border-t border-theme-border">
              <div className="font-mono text-sm"><span className="text-theme-muted text-xs mr-2">TEMP:</span> {tempValue.toFixed(1)}°C</div>
              <div className="font-mono text-sm"><span className="text-theme-muted text-xs mr-2">HUMIDITY:</span> {humidityValue.toFixed(0)}%</div>
            </div>
          </div>
        </div>
      </div>

      {/* Right Column: Camera & Control */}
      <div className="w-1/2 flex flex-col gap-4 h-full">
        {/* Camera Panel */}
        <div className="panel flex-1 flex flex-col">
          <div className="flex justify-between items-center mb-3 shrink-0">
            <div className="flex items-center gap-3">
              <h2 className="font-mono text-sm font-bold text-brand-blue uppercase tracking-widest flex items-center gap-2">
                <span className="material-symbols-outlined text-lg">videocam</span>
                Live Feed
              </h2>
              <span className="text-status-error text-xs flex items-center font-mono tracking-widest font-bold">
                <span className="w-2 h-2 bg-status-error rounded-full mr-2 animate-pulse shadow-[0_0_8px_rgba(239,68,68,0.8)]"></span>
                LIVE
              </span>
            </div>
            <div className="flex bg-theme-bg border border-theme-border p-1 rounded">
              {['RGB', 'THERMAL', 'NIGHT'].map(mode => (
                <button 
                  key={mode}
                  onClick={() => setCameraMode(mode)}
                  className={`px-3 py-1 font-mono text-xs rounded transition-colors ${
                    cameraMode === mode 
                      ? 'bg-theme-surface text-brand-blue font-bold shadow-[0_0_8px_rgba(59,130,246,0.1)]' 
                      : 'text-theme-muted hover:text-theme-text hover:bg-theme-surface/50'
                  }`}
                >
                  {mode}
                </button>
              ))}
            </div>
          </div>
          
          <div className="inset-panel flex-1 relative flex items-center justify-center overflow-hidden border-2 border-theme-border/50 bg-black">
            {/* MJPEG Stream from web_video_server */}
            <img 
              src={`/stream?topic=${cameraMode === 'RGB' ? '/rover01/camera/image_raw' : cameraMode === 'THERMAL' ? '/rover01/thermal/image' : '/rover01/nightvision/image'}`}
              className={`absolute inset-0 w-full h-full object-cover transition-opacity duration-300`}
              alt={`Rover ${cameraMode} Camera Feed`} 
            />
            
            {/* Night Vision green tint effect overlay */}
            {cameraMode === 'NIGHT' && (
              <div className="absolute inset-0 bg-green-500/20 mix-blend-multiply pointer-events-none"></div>
            )}
            
            {/* Thermal Vision effect overlay */}
            {cameraMode === 'THERMAL' && (
              <div className="absolute inset-0 bg-gradient-to-tr from-purple-900/40 via-red-500/20 to-yellow-500/20 mix-blend-color pointer-events-none"></div>
            )}

            {/* HUD Overlays */}
            <div className="absolute top-3 right-3 font-mono text-xs text-brand-blue bg-black/70 px-2 py-1 rounded border border-brand-blue/50 backdrop-blur-sm">
              {new Date().toISOString().replace('T', ' ').substring(0, 19)} UTC
            </div>
            
            <div className="absolute bottom-3 left-3 flex gap-4 text-brand-blue font-mono text-xs bg-black/70 px-2 py-1 rounded border border-brand-blue/50 backdrop-blur-sm">
              <div>PITCH: +2.4°</div>
              <div>ROLL: -0.1°</div>
            </div>
            
            {/* Crosshair */}
            <div className="absolute top-1/2 left-1/2 transform -translate-x-1/2 -translate-y-1/2 w-12 h-12 border border-brand-blue/40 rounded-full flex items-center justify-center pointer-events-none">
              <div className="w-1.5 h-1.5 bg-brand-blue rounded-full shadow-[0_0_5px_rgba(59,130,246,1)]"></div>
              <div className="absolute top-0 bottom-0 left-1/2 w-[1px] bg-brand-blue/30 h-full transform -translate-x-1/2"></div>
              <div className="absolute left-0 right-0 top-1/2 h-[1px] bg-brand-blue/30 w-full transform -translate-y-1/2"></div>
            </div>
          </div>
        </div>

        {/* Control Panel */}
        <div className="panel h-52 shrink-0 flex flex-col">
          <div className="flex justify-between items-center mb-4">
            <h2 className="font-mono text-xs text-theme-muted uppercase tracking-widest flex items-center gap-2">
              <span className="material-symbols-outlined text-base">gamepad</span>
              Teleop Control
            </h2>
            <div className="flex bg-theme-bg border border-theme-border rounded p-1">
              {['MANUAL', 'AUTO'].map(mode => (
                <button 
                  key={mode}
                  onClick={() => handleTeleopModeChange(mode)}
                  className={`px-3 py-1 font-mono text-xs rounded transition-colors ${
                    teleopMode === mode 
                      ? 'bg-theme-surface text-brand-blue font-bold shadow-[0_0_8px_rgba(59,130,246,0.1)]' 
                      : 'text-theme-muted hover:text-theme-text hover:bg-theme-surface/50'
                  }`}
                >
                  {mode}
                </button>
              ))}
            </div>
          </div>
          
          <div className="flex-1 flex gap-8 items-center px-2">
            {/* D-PAD / Virtual Joystick */}
            <div 
              ref={joystickRef}
              className="relative w-32 h-32 bg-theme-bg border-2 border-theme-border rounded-full flex items-center justify-center"
              onMouseDown={handleJoystickStart}
              onMouseMove={handleJoystickMove}
              onMouseUp={handleJoystickEnd}
              onMouseLeave={handleJoystickEnd}
              onTouchStart={handleJoystickStart}
              onTouchMove={handleJoystickMove}
              onTouchEnd={handleJoystickEnd}
              style={{ touchAction: 'none' }}
            >
              {/* Deadzone indicator */}
              <div className="absolute inset-4 border border-theme-border/30 rounded-full pointer-events-none" />
              
              {/* Joystick Knob */}
              <div 
                ref={knobRef}
                className="absolute w-12 h-12 bg-theme-bg border-2 border-brand-blue rounded-full flex items-center justify-center cursor-grab active:cursor-grabbing transition-transform duration-75 ease-out shadow-[0_4px_12px_rgba(0,0,0,0.5)]"
                style={{
                  transform: `translate(${joystickPos.x}px, ${joystickPos.y}px)`,
                }}
              >
                <span className="material-symbols-outlined text-brand-blue text-xl">gamepad</span>
              </div>
              
              {/* WASD Labels */}
              <div className="absolute -top-8 left-1/2 -translate-x-1/2 text-[10px] font-mono text-theme-muted">W</div>
              <div className="absolute -bottom-8 left-1/2 -translate-x-1/2 text-[10px] font-mono text-theme-muted">S</div>
              <div className="absolute top-1/2 -left-8 -translate-y-1/2 text-[10px] font-mono text-theme-muted">A</div>
              <div className="absolute top-1/2 -right-8 -translate-y-1/2 text-[10px] font-mono text-theme-muted">D</div>
            </div>
            
            {/* Sliders & Toggles */}
            <div className="w-72 flex flex-col gap-6">
              <div className="space-y-3">
                <div className="flex justify-between">
                  <span className="text-[10px] font-bold uppercase text-theme-muted">Linear Velocity</span>
                  <span className="text-[10px] font-bold text-brand-blue">{(speed / 100).toFixed(2)} m/s</span>
                </div>
                <input 
                  type="range" 
                  min="0" 
                  max="100" 
                  value={speed}
                  onChange={(e) => setSpeed(parseInt(e.target.value))}
                  className="w-full h-1.5 bg-theme-bg border border-theme-border rounded-lg appearance-none cursor-pointer accent-brand-blue focus:outline-none focus:ring-2 focus:ring-brand-blue"
                />
              </div>

              <div className="flex items-center justify-between p-3 bg-theme-bg border border-theme-border rounded cursor-pointer hover:border-brand-blue/50 transition-colors"
                onClick={() => handleWaypointToggle()}
              >
                <div className="flex flex-col">
                  <span className="font-mono text-xs uppercase text-theme-text">Waypoint Mode</span>
                  <span className="text-[10px] text-theme-muted">{waypointMode ? 'AUTO NAV ACTIVE' : 'MANUAL CONTROL'}</span>
                </div>
                <div className={`w-10 h-5 rounded-full relative transition-colors ${waypointMode ? 'bg-brand-blue/20 border-brand-blue/50' : 'bg-theme-surface border-theme-border'} border`}>
                  <div className={`w-3.5 h-3.5 bg-brand-blue rounded-full absolute top-[2px] transition-all duration-300 shadow-[0_0_5px_rgba(59,130,246,0.8)] ${waypointMode ? 'left-[22px]' : 'left-[3px] bg-theme-muted shadow-none'}`}></div>
                </div>
              </div>
            </div>
          </div>
          
          {/* E-STOP Button */}
          <button
            ref={emergencyStopRef}
            tabIndex={0}
            aria-label="Emergency Stop - immediately halt rover"
            className="e-stop-btn flex flex-col items-center justify-center gap-1 active:scale-95 focus-visible transition-transform"
            onClick={() => publishEmergencyStop({ data: true })}
            onKeyDown={(e) => {
              if (e.key === ' ' || e.key === 'Enter') {
                e.preventDefault();
                publishEmergencyStop({ data: true });
              }
            }}
          >
            <span className="material-symbols-outlined text-4xl text-white">emergency</span>
            <span className="font-mono text-xs font-bold text-white uppercase tracking-tight leading-tight">EMERGENCY<br/>STOP</span>
          </button>
        </div>
      </div>
    </div>
  );
}