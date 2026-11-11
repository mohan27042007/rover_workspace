import { StrictMode } from 'react'
import { createRoot } from 'react-dom/client'
import { rosConnection } from './lib/ros'
import './index.css'
import App from './App.jsx'

// Initialize ROS connection on app load
rosConnection.connect(import.meta.env.VITE_PI_IP || '192.168.0.100').catch(err => {
  console.warn('ROS connection failed:', err);
});

createRoot(document.getElementById('root')).render(
  <StrictMode>
    <App />
  </StrictMode>,
)
EOF