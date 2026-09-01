import React from 'react';

export default function Diagnostics() {
  return (
    <div className="flex-1 flex items-center justify-center bg-theme-bg">
      <div className="text-center">
        <span className="material-symbols-outlined text-brand-blue text-5xl mb-4 opacity-50">memory</span>
        <h2 className="font-mono text-xl text-theme-text tracking-widest uppercase">System Diagnostics</h2>
        <p className="font-mono text-sm text-theme-muted mt-2">Module integration pending.</p>
      </div>
    </div>
  );
}
