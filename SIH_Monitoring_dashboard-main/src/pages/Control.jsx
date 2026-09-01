import React, { useState } from 'react';

export default function Control() {
  const [cameraMode, setCameraMode] = useState('RGB');
  const [teleopMode, setTeleopMode] = useState('MANUAL');
  const [speed, setSpeed] = useState(35);
  const [waypointMode, setWaypointMode] = useState(true);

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
            {/* Background Map Image */}
            <div 
              className="absolute inset-0 w-full h-full bg-cover bg-center opacity-80" 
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
                <div className="h-full bg-brand-blue shadow-[0_0_8px_rgba(59,130,246,0.6)]" style={{ width: '15%' }}></div>
              </div>
              <div className="w-24 font-mono text-sm text-brand-blue text-right">0.42 <span className="text-xs text-theme-muted">%LEL</span></div>
            </div>
            {/* CO Gauge */}
            <div className="flex items-center gap-3">
              <div className="w-12 font-mono text-sm text-right text-theme-text">CO</div>
              <div className="flex-1 h-2 inset-panel rounded-full overflow-hidden relative border-none">
                <div className="h-full bg-status-warning shadow-[0_0_8px_rgba(245,158,11,0.6)]" style={{ width: '40%' }}></div>
              </div>
              <div className="w-24 font-mono text-sm text-status-warning text-right">18 <span className="text-xs text-theme-muted">ppm</span></div>
            </div>
            {/* O2 Gauge */}
            <div className="flex items-center gap-3">
              <div className="w-12 font-mono text-sm text-right text-theme-text">O2</div>
              <div className="flex-1 h-2 inset-panel rounded-full overflow-hidden relative border-none">
                <div className="h-full bg-brand-blue shadow-[0_0_8px_rgba(59,130,246,0.6)]" style={{ width: '85%' }}></div>
              </div>
              <div className="w-24 font-mono text-sm text-brand-blue text-right">20.7<span className="text-xs text-theme-muted">%</span></div>
            </div>
            
            <div className="flex justify-between mt-3 pt-3 border-t border-theme-border">
              <div className="font-mono text-sm"><span className="text-theme-muted text-xs mr-2">TEMP:</span> 31.4°C</div>
              <div className="font-mono text-sm"><span className="text-theme-muted text-xs mr-2">HUMIDITY:</span> 67%</div>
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
            <img 
              src="/camera.png" 
              className={`absolute inset-0 w-full h-full object-cover transition-opacity duration-300 ${cameraMode !== 'RGB' ? 'opacity-50 grayscale mix-blend-screen' : 'opacity-90'}`} 
              alt="Rover Camera Feed" 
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
              2026-08-31 14:22:15 UTC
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
                  onClick={() => setTeleopMode(mode)}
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
            {/* D-PAD */}
            <div className="grid grid-cols-3 gap-2 w-28 h-28 shrink-0 relative opacity-80 hover:opacity-100 transition-opacity">
              <div className="col-start-2 inset-panel flex items-center justify-center rounded text-theme-muted font-mono hover:border-brand-blue hover:text-brand-blue hover:bg-brand-blue/10 transition-all cursor-pointer select-none active:scale-95 shadow-md">W</div>
              <div className="col-start-1 row-start-2 inset-panel flex items-center justify-center rounded text-theme-muted font-mono hover:border-brand-blue hover:text-brand-blue hover:bg-brand-blue/10 transition-all cursor-pointer select-none active:scale-95 shadow-md">A</div>
              <div className="col-start-2 row-start-2 inset-panel flex items-center justify-center rounded text-theme-muted font-mono hover:border-brand-blue hover:text-brand-blue hover:bg-brand-blue/10 transition-all cursor-pointer select-none active:scale-95 shadow-md">S</div>
              <div className="col-start-3 row-start-2 inset-panel flex items-center justify-center rounded text-theme-muted font-mono hover:border-brand-blue hover:text-brand-blue hover:bg-brand-blue/10 transition-all cursor-pointer select-none active:scale-95 shadow-md">D</div>
            </div>
            
            {/* Sliders & Toggles */}
            <div className="flex-1 flex flex-col gap-6">
              <div className="flex flex-col gap-3">
                <div className="flex justify-between font-mono text-xs">
                  <span className="text-theme-muted uppercase tracking-widest">Speed Limit</span>
                  <span className="text-brand-blue font-bold">{(speed / 100).toFixed(2)} m/s</span>
                </div>
                <input 
                  type="range" 
                  min="0" 
                  max="100" 
                  value={speed}
                  onChange={(e) => setSpeed(parseInt(e.target.value))}
                  className="w-full h-1.5 bg-theme-bg border border-theme-border rounded-lg appearance-none cursor-pointer accent-brand-blue shadow-inner" 
                />
              </div>
              
              <div 
                className="flex items-center justify-between p-3 border border-theme-border rounded bg-theme-bg cursor-pointer hover:border-brand-blue/50 transition-colors"
                onClick={() => setWaypointMode(!waypointMode)}
              >
                <span className="font-mono text-xs text-theme-text uppercase tracking-widest flex items-center gap-2">
                  <span className="material-symbols-outlined text-sm">route</span>
                  Waypoint Mode
                </span>
                <div className={`w-10 h-5 rounded-full relative transition-colors ${waypointMode ? 'bg-brand-blue/20 border-brand-blue/50' : 'bg-theme-surface border-theme-border'} border`}>
                  <div className={`w-3.5 h-3.5 bg-brand-blue rounded-full absolute top-[2px] transition-all duration-300 shadow-[0_0_5px_rgba(59,130,246,0.8)] ${waypointMode ? 'left-[22px]' : 'left-[3px] bg-theme-muted shadow-none'}`}></div>
                </div>
              </div>
            </div>
          </div>
        </div>
        
      </div>
    </div>
  );
}
