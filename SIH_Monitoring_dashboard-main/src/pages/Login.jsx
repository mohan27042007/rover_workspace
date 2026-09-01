import React, { useState } from 'react';
import { useNavigate } from 'react-router-dom';

export default function Login({ onLogin, toggleTheme, isDark }) {
  const [name, setName] = useState('');
  const [password, setPassword] = useState('');
  const [error, setError] = useState('');
  const navigate = useNavigate();

  const handleLogin = (e) => {
    e.preventDefault();
    if (name.toLowerCase() === 'trishul' && password === '1234') {
      onLogin();
      navigate('/control');
    } else {
      setError('AUTHORIZATION FAILED: INVALID CREDENTIALS');
    }
  };

  return (
    <div className="flex h-screen w-screen items-center justify-center bg-theme-bg text-theme-text font-mono relative overflow-hidden">
      
      {/* Floating Theme Toggle */}
      <button 
        onClick={toggleTheme}
        className="absolute top-6 right-6 w-10 h-10 rounded-full border border-theme-border flex items-center justify-center text-theme-muted hover:text-theme-text hover:bg-theme-border/50 transition-colors z-20 bg-theme-surface shadow-md"
        title="Toggle Theme"
      >
        <span className="material-symbols-outlined text-[20px]">
          {isDark ? 'light_mode' : 'dark_mode'}
        </span>
      </button>

      {/* Tactical Grid Background */}
      <div className="absolute inset-0 z-0 pointer-events-none opacity-20" style={{ backgroundImage: 'radial-gradient(#3B82F6 1px, transparent 1px)', backgroundSize: '40px 40px' }}></div>
      
      <div className="z-10 bg-theme-surface border border-theme-border p-8 rounded-lg shadow-2xl w-full max-w-md backdrop-blur-md relative">
        {/* Decorative corner accents */}
        <div className="absolute top-0 left-0 w-4 h-4 border-t-2 border-l-2 border-brand-blue rounded-tl"></div>
        <div className="absolute top-0 right-0 w-4 h-4 border-t-2 border-r-2 border-brand-blue rounded-tr"></div>
        <div className="absolute bottom-0 left-0 w-4 h-4 border-b-2 border-l-2 border-brand-blue rounded-bl"></div>
        <div className="absolute bottom-0 right-0 w-4 h-4 border-b-2 border-r-2 border-brand-blue rounded-br"></div>
        
        <div className="flex flex-col items-center mb-8">
          <span className="material-symbols-outlined text-brand-blue text-5xl mb-2 drop-shadow-[0_0_10px_rgba(59,130,246,0.5)]">security</span>
          <h1 className="text-2xl font-bold tracking-widest text-theme-text">HITL-AAMR</h1>
          <p className="text-[10px] text-theme-muted tracking-[0.2em] mt-1">SECURE TERMINAL ACCESS</p>
        </div>

        <form onSubmit={handleLogin} className="flex flex-col gap-6">
          <div className="flex flex-col gap-2">
            <label className="text-xs text-brand-blue uppercase tracking-widest">Operator Name</label>
            <input 
              type="text" 
              value={name}
              onChange={(e) => setName(e.target.value)}
              className="bg-theme-bg border border-theme-border focus:border-brand-blue focus:outline-none focus:ring-1 focus:ring-brand-blue rounded px-3 py-2 text-theme-text font-mono shadow-inner transition-colors"
              placeholder="Enter Name"
              autoComplete="off"
            />
          </div>
          
          <div className="flex flex-col gap-2">
            <label className="text-xs text-brand-blue uppercase tracking-widest">Passcode</label>
            <input 
              type="password" 
              value={password}
              onChange={(e) => setPassword(e.target.value)}
              className="bg-theme-bg border border-theme-border focus:border-brand-blue focus:outline-none focus:ring-1 focus:ring-brand-blue rounded px-3 py-2 text-theme-text font-mono shadow-inner transition-colors tracking-widest"
              placeholder="••••"
            />
          </div>

          {error && (
            <div className="bg-status-error/10 border border-status-error text-status-error text-xs p-2 rounded flex items-center gap-2 animate-pulse">
              <span className="material-symbols-outlined text-sm">warning</span>
              {error}
            </div>
          )}

          <button 
            type="submit"
            className="w-full bg-brand-blue/10 hover:bg-brand-blue/20 border border-brand-blue text-brand-blue font-bold uppercase tracking-widest py-3 rounded mt-2 transition-all shadow-[0_0_10px_rgba(59,130,246,0.1)] hover:shadow-[0_0_15px_rgba(59,130,246,0.3)] active:scale-[0.98]"
          >
            Authenticate
          </button>
        </form>
      </div>
    </div>
  );
}
