import React, { useState, useEffect } from 'react';
import { BrowserRouter as Router, Routes, Route, Navigate } from 'react-router-dom';
import Layout from './components/Layout';
import Login from './pages/Login';
import Control from './pages/Control';
import Map from './pages/Map';
import Log from './pages/Log';
import Comms from './pages/Comms';
import Alerts from './pages/Alerts';
import Diagnostics from './pages/Diagnostics';

function App() {
  const [isAuthenticated, setIsAuthenticated] = useState(false);
  const [theme, setTheme] = useState(() => localStorage.getItem('theme') || 'dark');

  // Handle theme switching
  useEffect(() => {
    if (theme === 'dark') {
      document.documentElement.classList.add('dark');
    } else {
      document.documentElement.classList.remove('dark');
    }
    localStorage.setItem('theme', theme);
  }, [theme]);

  const toggleTheme = () => {
    setTheme(prev => prev === 'dark' ? 'light' : 'dark');
  };

  return (
    <Router>
      <Routes>
        <Route 
          path="/login" 
          element={!isAuthenticated ? <Login onLogin={() => setIsAuthenticated(true)} toggleTheme={toggleTheme} isDark={theme === 'dark'} /> : <Navigate to="/control" replace />} 
        />
        
        <Route 
          path="/*" 
          element={
            isAuthenticated ? (
              <Layout toggleTheme={toggleTheme} isDark={theme === 'dark'}>
                <Routes>
                  <Route path="/" element={<Navigate to="/control" replace />} />
                  <Route path="/control" element={<Control />} />
                  <Route path="/map" element={<Map />} />
                  <Route path="/log" element={<Log />} />
                  <Route path="/comms" element={<Comms />} />
                  <Route path="/alerts" element={<Alerts />} />
                  <Route path="/diagnostics" element={<Diagnostics />} />
                  <Route path="*" element={<div className="flex-1 flex items-center justify-center text-theme-muted font-mono">Module not found or under construction.</div>} />
                </Routes>
              </Layout>
            ) : (
              <Navigate to="/login" replace />
            )
          } 
        />
      </Routes>
    </Router>
  );
}

export default App;
