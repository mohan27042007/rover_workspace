import React, { useState } from 'react';

const mockEvents = [
  {
    id: 1,
    time: '10:42:15.032',
    severity: 'Info',
    description: 'WP-03 reached successfully.',
    rover: 'ROVER 01',
    node: 'NAV-SYS'
  },
  {
    id: 2,
    time: '10:45:02.118',
    severity: 'Caution',
    description: 'CH4 levels rising (4.2%)',
    rover: 'ROVER 01',
    node: 'SENS-ENV'
  },
  {
    id: 3,
    time: '10:47:30.991',
    severity: 'Critical',
    description: 'Victim detected - Confidence 98%',
    rover: 'ROVER 01',
    node: 'SENS-OPT'
  },
  {
    id: 4,
    time: '10:48:12.440',
    severity: 'Info',
    description: 'Live video feed established.',
    rover: 'ROVER 01',
    node: 'COMMS'
  },
  {
    id: 5,
    time: '10:50:05.102',
    severity: 'Caution',
    description: 'Obstacle avoiding maneuver executed.',
    rover: 'ROVER 01',
    node: 'NAV-SYS'
  }
];

export default function Log() {
  const [filter, setFilter] = useState('All');

  const filteredEvents = filter === 'All' 
    ? mockEvents 
    : mockEvents.filter(event => event.severity === filter);

  const getSeverityStyle = (severity) => {
    switch (severity) {
      case 'Critical':
        return {
          row: 'bg-status-error/10',
          badge: 'border-status-error text-status-error bg-status-error/20 shadow-[0_0_10px_rgba(239,68,68,0.4)]',
          icon: <span className="material-symbols-outlined text-[12px] fill mr-1">warning</span>,
          text: 'font-bold text-status-error drop-shadow-[0_0_5px_rgba(239,68,68,0.5)]'
        };
      case 'Caution':
        return {
          row: 'bg-status-warning/5',
          badge: 'border-status-warning/50 text-status-warning bg-status-warning/10 shadow-[0_0_8px_rgba(245,158,11,0.2)]',
          icon: null,
          text: 'text-status-warning/90'
        };
      case 'Info':
      default:
        return {
          row: '',
          badge: 'border-brand-blue/50 text-brand-blue bg-brand-blue/10 shadow-[0_0_8px_rgba(59,130,246,0.2)]',
          icon: null,
          text: ''
        };
    }
  };

  return (
    <div className="flex-1 flex flex-col h-full bg-theme-bg p-2 gap-4">
      {/* Header Section */}
      <div className="flex justify-between items-end px-2">
        <div>
          <h2 className="font-mono text-xl text-brand-blue uppercase tracking-widest drop-shadow-[0_0_8px_rgba(59,130,246,0.5)]">System Event Log</h2>
          <p className="font-mono text-xs text-theme-muted mt-1">Real-time chronological telemetry and status events.</p>
        </div>
        
        {/* Filters */}
        <div className="flex bg-theme-surface border border-theme-border rounded p-1">
          {['All', 'Critical', 'Caution', 'Info'].map((f) => (
            <button 
              key={f}
              onClick={() => setFilter(f)}
              className={`px-4 py-1.5 font-mono text-xs uppercase transition-colors rounded-sm border-b-2 ${
                filter === f 
                  ? 'text-brand-blue border-brand-blue bg-brand-blue/10' 
                  : 'text-theme-muted border-transparent hover:text-theme-text'
              }`}
            >
              {f}
            </button>
          ))}
        </div>
      </div>

      {/* Data Panel */}
      <div className="flex-1 flex flex-col panel p-0 overflow-hidden">
        {/* Table Header */}
        <div className="grid grid-cols-12 gap-4 px-6 py-3 bg-theme-surface border-b border-theme-border font-mono text-xs text-theme-muted uppercase tracking-widest sticky top-0 z-10">
          <div className="col-span-2 text-right">Time (UTC)</div>
          <div className="col-span-2">Severity</div>
          <div className="col-span-4">Event Description</div>
          <div className="col-span-2 text-right">Rover ID</div>
          <div className="col-span-2">Source Node</div>
        </div>

        {/* Table Body (Scrollable) */}
        <div className="flex-1 overflow-y-auto font-mono text-sm text-theme-text bg-theme-bg">
          
          {filteredEvents.length > 0 ? (
            filteredEvents.map((event) => {
              const style = getSeverityStyle(event.severity);
              return (
                <div key={event.id} className={`grid grid-cols-12 gap-4 px-6 py-3 border-b border-theme-border hover:bg-theme-surface/50 transition-colors items-center ${style.row}`}>
                  <div className="col-span-2 text-right text-theme-muted">{event.time}</div>
                  <div className="col-span-2 flex items-center">
                    <span className={`inline-flex items-center px-2 py-0.5 border rounded text-[10px] uppercase tracking-widest ${style.badge}`}>
                      {style.icon}
                      {event.severity}
                    </span>
                  </div>
                  <div className={`col-span-4 truncate ${style.text}`}>{event.description}</div>
                  <div className="col-span-2 text-right text-brand-blue">{event.rover}</div>
                  <div className="col-span-2 text-theme-muted">{event.node}</div>
                </div>
              );
            })
          ) : (
            <div className="flex items-center justify-center h-32 font-mono text-theme-muted">
              No events found for severity: {filter.toUpperCase()}
            </div>
          )}
          
        </div>

        {/* Table Footer */}
        <div className="bg-theme-surface p-3 border-t border-theme-border flex justify-between items-center text-theme-muted font-mono text-xs shrink-0">
          <span>Showing {filteredEvents.length} event{filteredEvents.length !== 1 ? 's' : ''}</span>
          <div className="flex gap-2">
            <button className="px-3 py-1 bg-theme-bg border border-theme-border hover:bg-theme-border rounded transition-colors" disabled>&lt; Prev</button>
            <button className="px-3 py-1 bg-theme-bg border border-theme-border hover:bg-brand-blue/20 hover:border-brand-blue/50 hover:text-brand-blue rounded transition-colors text-theme-text" disabled>Next &gt;</button>
          </div>
        </div>
      </div>
    </div>
  );
}
