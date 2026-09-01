import React from 'react';

export default function Comms() {
  return (
    <div className="flex-1 flex flex-col h-full bg-theme-bg p-2 gap-6 overflow-y-auto">
      {/* Header Section */}
      <div className="flex justify-between items-end px-2">
        <div>
          <h2 className="font-mono text-xl text-brand-blue uppercase tracking-widest drop-shadow-[0_0_8px_rgba(59,130,246,0.5)]">Communications Array</h2>
          <p className="font-mono text-xs text-theme-muted mt-1">Live mesh network topology and telemetry streams.</p>
        </div>
        <div className="flex gap-2">
          <span className="font-mono text-xs px-3 py-1 bg-status-success/10 border border-status-success text-status-success rounded uppercase tracking-wider">
            UPLINK: SECURE
          </span>
        </div>
      </div>

      <div className="grid grid-cols-1 md:grid-cols-2 gap-6 px-2 pb-6">
        
        {/* Link Status Panel */}
        <div className="panel flex flex-col gap-4">
          <h3 className="font-mono text-sm text-theme-muted uppercase border-b border-theme-border pb-2 mb-2">Link Status</h3>
          <div className="flex justify-between items-center bg-theme-bg p-3 border border-theme-border rounded">
            <span className="font-mono text-xs text-theme-muted">SIGNAL STRENGTH</span>
            <span className="font-mono font-bold text-status-success">HIGH</span>
          </div>
          <div className="flex justify-between items-center bg-theme-bg p-3 border border-theme-border rounded">
            <span className="font-mono text-xs text-theme-muted">QUALITY (LQI)</span>
            <span className="font-mono font-bold text-theme-text font-bold">78%</span>
          </div>
          <div className="flex justify-between items-center bg-theme-bg p-3 border border-theme-border rounded">
            <span className="font-mono text-xs text-theme-muted">LATENCY (RTT)</span>
            <span className="font-mono font-bold text-theme-text font-bold">24ms</span>
          </div>
        </div>

        {/* Network Path Panel */}
        <div className="panel flex flex-col gap-4">
          <h3 className="font-mono text-sm text-theme-muted uppercase border-b border-theme-border pb-2 mb-2">Network Path</h3>
          <div className="flex justify-between items-center p-4 bg-theme-bg border border-theme-border rounded relative">
            <div className="flex flex-col items-center gap-2 z-10">
              <span className="material-symbols-outlined text-brand-blue text-2xl">robot_2</span>
              <span className="font-mono text-[10px] text-theme-muted">ROVER 01</span>
            </div>
            
            <span className="material-symbols-outlined text-theme-border">arrow_forward</span>
            
            <div className="flex flex-col items-center gap-2 z-10">
              <span className="material-symbols-outlined text-status-success text-2xl">router</span>
              <span className="font-mono text-[10px] text-theme-muted">NODE 04</span>
            </div>
            
            <span className="material-symbols-outlined text-theme-border">arrow_forward</span>
            
            <div className="flex flex-col items-center gap-2 z-10">
              <span className="material-symbols-outlined text-status-success text-2xl">settings_input_antenna</span>
              <span className="font-mono text-[10px] text-theme-muted">GATEWAY</span>
            </div>

            <span className="material-symbols-outlined text-theme-border">arrow_forward</span>
            
            <div className="flex flex-col items-center gap-2 z-10">
              <span className="material-symbols-outlined text-brand-blue text-2xl">dns</span>
              <span className="font-mono text-[10px] text-theme-muted">COMMAND</span>
            </div>
          </div>
        </div>

        {/* Data Priority Panel */}
        <div className="panel md:col-span-2 flex flex-col gap-4">
          <h3 className="font-mono text-sm text-theme-muted uppercase border-b border-theme-border pb-2 mb-2">Data Stream Priority</h3>
          
          <div className="flex flex-col gap-2">
            <div className="flex justify-between items-center p-3 bg-status-error/10 border border-status-error/50 rounded">
              <div className="flex items-center gap-2">
                <span className="material-symbols-outlined text-status-error text-sm">warning</span>
                <span className="font-mono text-xs font-bold text-status-error tracking-widest">CRITICAL</span>
              </div>
              <span className="font-mono text-xs text-theme-text">E-STOP, Gas Alarms</span>
            </div>

            <div className="flex justify-between items-center p-3 bg-status-warning/10 border border-status-warning/50 rounded">
              <div className="flex items-center gap-2">
                <span className="material-symbols-outlined text-status-warning text-sm">priority_high</span>
                <span className="font-mono text-xs font-bold text-status-warning tracking-widest">IMPORTANT</span>
              </div>
              <span className="font-mono text-xs text-theme-text">Telemetry, Nav</span>
            </div>

            <div className="flex justify-between items-center p-3 bg-theme-bg border border-theme-border rounded">
              <div className="flex items-center gap-2">
                <span className="material-symbols-outlined text-brand-blue text-sm">info</span>
                <span className="font-mono text-xs font-bold text-brand-blue tracking-widest">BULK</span>
              </div>
              <span className="font-mono text-xs text-theme-muted">Video Feed (Adaptive)</span>
            </div>
          </div>
        </div>

      </div>
    </div>
  );
}
