import React from 'react';
import { Link, useLocation } from 'react-router-dom';

const navItems = [
  { path: '/control', icon: 'dashboard', label: 'Mission Control' },
  { path: '/map', icon: 'map', label: 'Map View' },
  { path: '/log', icon: 'list_alt', label: 'Event Log' },
  { path: '/comms', icon: 'forum', label: 'Communication' },
  { path: '/alerts', icon: 'warning', label: 'Alerts' },
  { path: '/diagnostics', icon: 'memory', label: 'Diagnostics' },
];

export default function Layout({ children, toggleTheme, isDark }) {
  const location = useLocation();

  return (
    <div className="flex h-screen w-full bg-theme-bg text-theme-text font-sans antialiased overflow-hidden transition-colors duration-300">
      
      {/* Sidebar */}
      <nav className="w-64 bg-theme-surface border-r border-theme-border flex flex-col z-40 shrink-0">
        <div className="p-4 flex items-center gap-3 border-b border-theme-border">
          <div className="w-10 h-10 rounded bg-theme-bg flex items-center justify-center border border-theme-border text-brand-blue shadow-[0_0_10px_rgba(59,130,246,0.2)]">
            <span className="material-symbols-outlined">account_circle</span>
          </div>
          <div>
            <h1 className="font-mono text-brand-blue font-bold tracking-wider">OP-0142</h1>
            <p className="text-xs text-theme-muted uppercase tracking-widest">Sector 7G Rescue</p>
          </div>
        </div>

        <div className="flex-1 overflow-y-auto py-4 flex flex-col gap-1">
          {navItems.map(item => (
            <Link
              key={item.path}
              to={item.path}
              className={`nav-link ${location.pathname === item.path ? 'active' : ''}`}
            >
              <span className="material-symbols-outlined">{item.icon}</span>
              <span className="text-sm font-medium tracking-wide">{item.label}</span>
            </Link>
          ))}
        </div>

        <div className="p-4 border-t border-theme-border">
          <button className="w-full bg-status-error/10 text-status-error border border-status-error hover:bg-status-error hover:text-white uppercase tracking-widest text-xs py-3 rounded transition-colors flex items-center justify-center gap-2 font-bold shadow-[0_0_15px_rgba(239,68,68,0.2)]">
            <span className="material-symbols-outlined text-base">dangerous</span>
            System Override
          </button>
        </div>
      </nav>

      {/* Main Content Area */}
      <div className="flex-1 flex flex-col relative overflow-hidden">
        
        {/* Topbar */}
        <header className="h-14 bg-theme-surface border-b border-theme-border flex justify-between items-center px-6 shrink-0 z-30 shadow-md">
          <div className="flex items-center gap-4">
            <span className="font-mono text-xl font-bold text-brand-blue tracking-widest drop-shadow-[0_0_8px_rgba(59,130,246,0.5)]">HITL-AAMR</span>
            <span className="text-xs text-theme-muted uppercase tracking-widest border-l border-theme-border pl-4">Live Telemetry</span>
          </div>
          
          <div className="flex items-center gap-6">
            <div className="flex items-center gap-4 text-theme-muted border-r border-theme-border pr-6">
              <div className="flex items-center gap-1.5 text-status-success">
                <span className="material-symbols-outlined text-lg">signal_cellular_alt</span>
                <span className="font-mono text-xs">98%</span>
              </div>
              <div className="flex items-center gap-1.5 text-brand-blue">
                <span className="material-symbols-outlined text-lg">battery_charging_full</span>
                <span className="font-mono text-xs">82%</span>
              </div>
              <div className="flex items-center gap-1.5 text-theme-text">
                <span className="material-symbols-outlined text-lg">timer</span>
                <span className="font-mono text-xs">04:22:15</span>
              </div>
            </div>
            <div className="font-mono text-sm font-bold px-3 py-1 bg-theme-bg border border-theme-border rounded text-theme-text tracking-widest transition-colors">
              ROVER 01
            </div>

            <button 
              onClick={toggleTheme}
              className="w-8 h-8 rounded-full border border-theme-border flex items-center justify-center text-theme-muted hover:text-theme-text hover:bg-theme-border/50 transition-colors"
              title="Toggle Theme"
            >
              <span className="material-symbols-outlined text-[18px]">
                {isDark ? 'light_mode' : 'dark_mode'}
              </span>
            </button>

            <button className="e-stop-btn text-sm">
              E-STOP
            </button>
          </div>
        </header>

        {/* Dynamic Page Content */}
        <main className="flex-1 overflow-hidden flex flex-col p-4 bg-theme-bg relative">
          {children}
        </main>

        {/* Footer Marquee Alerts */}
        <footer className="h-10 shrink-0 bg-theme-surface border-t border-theme-border flex items-center px-4 overflow-hidden shadow-[0_-4px_6px_-1px_rgba(0,0,0,0.1)]">
          <div className="flex items-center gap-2 font-mono text-xs whitespace-nowrap w-full animate-marquee">
            <span className="text-status-error font-bold">[CRITICAL]</span> <span className="text-theme-text mr-12">Comm link latency spike detected in Sector 4.</span>
            <span className="text-status-warning font-bold">[CAUTION]</span> <span className="text-theme-text mr-12">Battery degradation higher than expected on Motor B.</span>
            <span className="text-brand-blue font-bold">[INFO]</span> <span className="text-theme-text mr-12">Waypoint 01 reached successfully. Proceeding to WP-02.</span>
            
            {/* Duplicated for seamless marquee */}
            <span className="text-status-error font-bold">[CRITICAL]</span> <span className="text-theme-text mr-12">Comm link latency spike detected in Sector 4.</span>
            <span className="text-status-warning font-bold">[CAUTION]</span> <span className="text-theme-text mr-12">Battery degradation higher than expected on Motor B.</span>
            <span className="text-brand-blue font-bold">[INFO]</span> <span className="text-theme-text mr-12">Waypoint 01 reached successfully. Proceeding to WP-02.</span>
          </div>
        </footer>

      </div>
    </div>
  );
}
