import React, { useState } from 'react';

export default function Map() {
  const [viewMode, setViewMode] = useState('2D');
  const [layers, setLayers] = useState({
    occupancy: true,
    hazards: true,
    victims: false,
  });

  const toggleLayer = (layer) => {
    setLayers(prev => ({ ...prev, [layer]: !prev[layer] }));
  };

  // Mock data for dynamic overlays
  const hazardMarkers = [
    { top: '35%', left: '42%', type: 'GAS' },
    { top: '22%', left: '60%', type: 'TEMP' },
    { top: '65%', left: '75%', type: 'CAVE-IN' },
    { top: '48%', left: '25%', type: 'WATER' },
    { top: '70%', left: '50%', type: 'GAS' },
  ];

  const victimMarkers = [
    { top: '45%', left: '55%', id: 'V-01', confidence: '98%' },
    { top: '75%', left: '40%', id: 'V-02', confidence: '64%' },
  ];

  return (
    <div className="flex-1 flex gap-4 h-full relative overflow-hidden">
      
      {/* Map Overlay Controls */}
      <div className="absolute top-4 left-4 z-20 flex gap-2">
        <div className="bg-theme-surface/90 border border-theme-border rounded p-1 flex backdrop-blur-sm shadow-lg">
          <button 
            onClick={() => setViewMode('2D')}
            className={`px-4 py-1 font-mono text-xs font-bold transition-all ${viewMode === '2D' ? 'text-brand-blue border-b-2 border-brand-blue shadow-[0_0_8px_rgba(59,130,246,0.2)] bg-brand-blue/10' : 'text-theme-muted hover:text-theme-text'}`}
          >
            2D VIEW
          </button>
          <button 
            onClick={() => setViewMode('3D')}
            className={`px-4 py-1 font-mono text-xs font-bold transition-all ${viewMode === '3D' ? 'text-brand-blue border-b-2 border-brand-blue shadow-[0_0_8px_rgba(59,130,246,0.2)] bg-brand-blue/10' : 'text-theme-muted hover:text-theme-text'}`}
          >
            3D VIEW
          </button>
        </div>
      </div>

      <div className="absolute bottom-4 left-4 z-20">
        <div className="bg-theme-surface/90 border border-theme-border rounded p-2 backdrop-blur-sm shadow-lg">
          <span className="font-mono text-xs text-theme-muted tracking-widest">SCALE: 1:500</span>
        </div>
      </div>

      {/* Main Map Background */}
      <div 
        className={`absolute inset-0 bg-theme-bg bg-cover bg-center z-0 transition-all duration-500 ${layers.occupancy ? 'opacity-80' : 'opacity-10 grayscale brightness-50 blur-[2px]'}`}
        style={{ backgroundImage: "url('/map.png')" }}
      ></div>

      {/* Grid Overlay when Occupancy is off to keep the map feel */}
      {!layers.occupancy && (
        <div className="absolute inset-0 z-0 pointer-events-none" style={{ backgroundImage: 'radial-gradient(#2A3441 1px, transparent 1px)', backgroundSize: '40px 40px' }}></div>
      )}

      {/* Dynamic Hazard Layer */}
      {layers.hazards && hazardMarkers.map((hazard, index) => (
        <div key={`hazard-${index}`} className="absolute z-10 transform -translate-x-1/2 -translate-y-1/2 animate-pulse" style={{ top: hazard.top, left: hazard.left }}>
          <div className="flex flex-col items-center gap-1 bg-theme-bg/80 p-1 border border-status-warning/50 rounded backdrop-blur-sm shadow-[0_0_15px_rgba(245,158,11,0.3)]">
            <span className="material-symbols-outlined text-status-warning text-sm">warning</span>
            <span className="font-mono text-[9px] text-status-warning font-bold tracking-widest">{hazard.type}</span>
          </div>
        </div>
      ))}

      {/* Dynamic Victim Layer */}
      {layers.victims && victimMarkers.map((victim, index) => (
        <div key={`victim-${index}`} className="absolute z-10 transform -translate-x-1/2 -translate-y-1/2" style={{ top: victim.top, left: victim.left }}>
          <div className="relative flex flex-col items-center gap-1 bg-brand-blue/20 p-1 border border-brand-blue rounded backdrop-blur-sm shadow-[0_0_15px_rgba(59,130,246,0.5)]">
            {/* Ping animation behind marker */}
            <div className="absolute inset-0 border border-brand-blue rounded animate-ping opacity-50"></div>
            <span className="material-symbols-outlined text-brand-blue text-sm relative z-10">person_search</span>
            <div className="flex flex-col items-center relative z-10">
              <span className="font-mono text-[10px] text-brand-blue font-bold">{victim.id}</span>
              <span className="font-mono text-[8px] text-brand-blue">{victim.confidence}</span>
            </div>
          </div>
        </div>
      ))}

      {/* Spatial Telemetry Sidebar (Overlay on right) */}
      <div className="absolute top-4 right-4 bottom-4 w-80 bg-theme-surface/95 border border-theme-border rounded-lg shadow-2xl z-20 flex flex-col backdrop-blur-md">
        <div className="p-4 border-b border-theme-border bg-theme-bg/50 rounded-t-lg">
          <h2 className="font-mono text-sm text-brand-blue tracking-widest font-bold">SPATIAL TELEMETRY</h2>
          <span className="font-mono text-[10px] text-theme-muted uppercase tracking-widest">Rover 01 Live Data</span>
        </div>

        <div className="flex-1 p-4 overflow-y-auto flex flex-col gap-6">
          
          <div>
            <h3 className="font-mono text-[10px] text-theme-muted uppercase tracking-widest mb-2 border-b border-theme-border pb-1">Position (Global)</h3>
            <div className="grid grid-cols-2 gap-2">
              <div className="bg-theme-bg border border-theme-border p-2 rounded flex flex-col">
                <span className="font-mono text-[10px] text-theme-muted">X-COORD</span>
                <span className="font-mono text-brand-blue font-bold">4521.88</span>
              </div>
              <div className="bg-theme-bg border border-theme-border p-2 rounded flex flex-col">
                <span className="font-mono text-[10px] text-theme-muted">Y-COORD</span>
                <span className="font-mono text-brand-blue font-bold">-1092.45</span>
              </div>
              <div className="bg-theme-bg border border-theme-border p-2 rounded flex flex-col col-span-2">
                <span className="font-mono text-[10px] text-theme-muted">Z-DEPTH</span>
                <span className="font-mono text-status-warning font-bold">-450.00 M</span>
              </div>
            </div>
          </div>

          <div>
            <h3 className="font-mono text-[10px] text-theme-muted uppercase tracking-widest mb-2 border-b border-theme-border pb-1">Orientation & Velocity</h3>
            <div className="flex flex-col gap-2">
              <div className="bg-theme-bg border border-theme-border p-2 rounded flex justify-between items-center">
                <span className="font-mono text-xs text-theme-muted">HEADING</span>
                <span className="font-mono text-brand-blue font-bold">274.5° W</span>
              </div>
              <div className="bg-theme-bg border border-theme-border p-2 rounded flex justify-between items-center">
                <span className="font-mono text-xs text-theme-muted">LINEAR VELOCITY</span>
                <span className="font-mono text-theme-text">1.2 M/S</span>
              </div>
            </div>
          </div>

          <div>
            <h3 className="font-mono text-[10px] text-theme-muted uppercase tracking-widest mb-2 border-b border-theme-border pb-1">Map Layers</h3>
            <div className="flex flex-col gap-2">
              
              {/* Occupancy Toggle */}
              <div 
                onClick={() => toggleLayer('occupancy')}
                className={`flex justify-between items-center p-2 rounded cursor-pointer transition-colors border ${layers.occupancy ? 'bg-brand-blue/10 border-brand-blue/50' : 'bg-theme-bg border-theme-border opacity-70 hover:opacity-100'}`}
              >
                <div className="flex items-center gap-2">
                  <span className={`material-symbols-outlined text-sm ${layers.occupancy ? 'text-brand-blue' : 'text-theme-muted'}`}>grid_on</span>
                  <span className={`font-mono text-xs font-bold ${layers.occupancy ? 'text-brand-blue' : 'text-theme-muted'}`}>Occupancy</span>
                </div>
                <div className={`w-8 h-4 rounded-full relative transition-colors ${layers.occupancy ? 'bg-brand-blue' : 'bg-theme-surface border border-theme-border'}`}>
                  <div className={`w-3 h-3 rounded-full absolute top-[50%] transform -translate-y-1/2 transition-all duration-300 ${layers.occupancy ? 'bg-white right-[2px]' : 'bg-theme-muted left-[2px]'}`}></div>
                </div>
              </div>

              {/* Hazards Toggle */}
              <div 
                onClick={() => toggleLayer('hazards')}
                className={`flex justify-between items-center p-2 rounded cursor-pointer transition-colors border ${layers.hazards ? 'bg-status-warning/10 border-status-warning/50' : 'bg-theme-bg border-theme-border opacity-70 hover:opacity-100'}`}
              >
                <div className="flex items-center gap-2">
                  <span className={`material-symbols-outlined text-sm ${layers.hazards ? 'text-status-warning' : 'text-theme-muted'}`}>warning</span>
                  <span className={`font-mono text-xs font-bold ${layers.hazards ? 'text-status-warning' : 'text-theme-muted'}`}>Hazards</span>
                </div>
                <div className={`w-8 h-4 rounded-full relative transition-colors ${layers.hazards ? 'bg-status-warning' : 'bg-theme-surface border border-theme-border'}`}>
                  <div className={`w-3 h-3 rounded-full absolute top-[50%] transform -translate-y-1/2 transition-all duration-300 ${layers.hazards ? 'bg-white right-[2px]' : 'bg-theme-muted left-[2px]'}`}></div>
                </div>
              </div>
              
              {/* Victims Toggle */}
              <div 
                onClick={() => toggleLayer('victims')}
                className={`flex justify-between items-center p-2 rounded cursor-pointer transition-colors border ${layers.victims ? 'bg-status-success/10 border-status-success/50' : 'bg-theme-bg border-theme-border opacity-70 hover:opacity-100'}`}
              >
                <div className="flex items-center gap-2">
                  <span className={`material-symbols-outlined text-sm ${layers.victims ? 'text-status-success' : 'text-theme-muted'}`}>person_search</span>
                  <span className={`font-mono text-xs font-bold ${layers.victims ? 'text-status-success' : 'text-theme-muted'}`}>Victims</span>
                </div>
                <div className={`w-8 h-4 rounded-full relative transition-colors ${layers.victims ? 'bg-status-success' : 'bg-theme-surface border border-theme-border'}`}>
                  <div className={`w-3 h-3 rounded-full absolute top-[50%] transform -translate-y-1/2 transition-all duration-300 ${layers.victims ? 'bg-white right-[2px]' : 'bg-theme-muted left-[2px]'}`}></div>
                </div>
              </div>

            </div>
          </div>

        </div>
      </div>

    </div>
  );
}
