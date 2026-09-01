import React from 'react';

export default function Architecture() {
  return (
    <>
      
{/* TopAppBar from JSON (Suppressed Top Row Links for SideNav Layout - assuming Desktop focus based on complexity) */}
{/* Note: TopAppBar nav links are typically hidden when SideNav is present, keeping actions and branding */}
<header className="bg-surface-container-low dark:bg-surface-container-low docked full-width top-0 border-b border-outline-variant flat no shadows flex justify-between items-center w-full px-gutter h-12 z-50">
<div className="flex items-center gap-4">
<span className="font-telemetry-lg text-telemetry-lg font-bold text-primary-fixed-dim">HITL-AAMR</span>
</div>
{/* Navigation Links hidden on desktop as per usual SideNav layout, but included for JSON compliance if md:flex was needed */}
<nav className="hidden md:flex items-center gap-6 h-full">
<a className="text-on-surface-variant font-label-standard text-label-standard hover:bg-surface-container-highest transition-colors active:scale-95 duration-75 flex items-center h-full px-2" href="#">Control</a>
<a className="text-on-surface-variant font-label-standard text-label-standard hover:bg-surface-container-highest transition-colors active:scale-95 duration-75 flex items-center h-full px-2" href="#">Map</a>
<a className="text-on-surface-variant font-label-standard text-label-standard hover:bg-surface-container-highest transition-colors active:scale-95 duration-75 flex items-center h-full px-2" href="#">Log</a>
<a className="text-on-surface-variant font-label-standard text-label-standard hover:bg-surface-container-highest transition-colors active:scale-95 duration-75 flex items-center h-full px-2" href="#">Comms</a>
<a className="text-on-surface-variant font-label-standard text-label-standard hover:bg-surface-container-highest transition-colors active:scale-95 duration-75 flex items-center h-full px-2" href="#">Alerts</a>
<a className="text-primary-fixed-dim border-b-2 border-primary-fixed-dim pb-1 hover:bg-surface-container-highest transition-colors active:scale-95 duration-75 flex items-center h-full px-2" href="#">Settings</a>
</nav>
<div className="flex items-center gap-4 h-full">
<div className="flex items-center gap-3">
<span className="material-symbols-outlined text-primary-fixed-dim" data-icon="signal_cellular_alt">signal_cellular_alt</span>
<span className="material-symbols-outlined text-primary-fixed-dim" data-icon="battery_charging_full">battery_charging_full</span>
<span className="material-symbols-outlined text-primary-fixed-dim" data-icon="timer">timer</span>
</div>
<button className="font-telemetry-md text-telemetry-md text-primary-fixed-dim px-3 py-1 border border-outline-variant rounded hover:bg-surface-container-highest transition-colors">ROVER 01</button>
<button className="bg-[#FF1744] text-white font-telemetry-md text-telemetry-md font-bold px-4 py-1 h-full border-2 border-[#FF1744] hover:bg-[#D50000] transition-colors flex items-center">E-STOP</button>
</div>
</header>
<div className="flex flex-1 overflow-hidden relative">
{/* SideNavBar from JSON (Architecture active based on subject intent) */}
<aside className="bg-surface-dim dark:bg-surface-dim docked left-0 h-full w-64 border-r border-outline-variant flat no shadows fixed left-0 top-12 bottom-0 flex flex-col z-40 hidden md:flex">
<div className="p-4 border-b border-outline-variant mb-2">
<div className="flex items-center gap-3 mb-4">
<div className="w-10 h-10 rounded-full bg-surface-container-highest border border-outline flex items-center justify-center overflow-hidden">
<img alt="User Operator" className="object-cover w-full h-full opacity-80 mix-blend-screen" data-alt="A macro shot of a sleek, dark metallic helmet visor reflecting glowing cyan digital data streams in a highly technical control room environment, sharp focus, industrial aesthetic." src="https://lh3.googleusercontent.com/aida-public/AB6AXuD4bKBIb2Tg2_nu1iLmiFpWjPsxLpcfanSYyAXo_IhQk9f_uy3oAXnXiXbOe-dnt6OL0ZN5dVLW5lIpO-Riip2Z_yFNjK0v7RZPVw-nYzP2kYKxQ3X-MCZz6XHA-hJ6x_Pagjsu4_Lx8l9us-6_UQ8KZ8UucmDE6mEa__ECqL-uSdNLGk8NKV7HzdxEtdxpYALAmS9SF61qC_oK0F5TuEZnvNJV_hst7HO2QCW78vcxUzRROMYxtmdudQ"/>
</div>
<div>
<div className="font-telemetry-md text-telemetry-md text-primary">OP-0142</div>
<div className="font-telemetry-sm text-telemetry-sm text-on-surface-variant">Sector 7G Rescue</div>
</div>
</div>
<button className="w-full bg-[#FF1744] text-white font-telemetry-md text-telemetry-md font-bold py-2 border-2 border-[#FF1744] hover:bg-[#D50000] transition-colors">EMERGENCY OVERRIDE</button>
</div>
<nav className="flex-1 overflow-y-auto py-2">
<a className="flex items-center gap-3 px-4 py-3 text-on-surface-variant hover:text-on-surface hover:bg-surface-container-high transition-all duration-150 ease-in-out group" href="#">
<span className="material-symbols-outlined" data-icon="dashboard">dashboard</span>
<span className="font-label-standard text-label-standard">Mission Control</span>
</a>
<a className="flex items-center gap-3 px-4 py-3 text-on-surface-variant hover:text-on-surface hover:bg-surface-container-high transition-all duration-150 ease-in-out group" href="#">
<span className="material-symbols-outlined" data-icon="assignment">assignment</span>
<span className="font-label-standard text-label-standard">Mission</span>
</a>
<a className="flex items-center gap-3 px-4 py-3 text-on-surface-variant hover:text-on-surface hover:bg-surface-container-high transition-all duration-150 ease-in-out group" href="#">
<span className="material-symbols-outlined" data-icon="map">map</span>
<span className="font-label-standard text-label-standard">Map</span>
</a>
<a className="flex items-center gap-3 px-4 py-3 text-on-surface-variant hover:text-on-surface hover:bg-surface-container-high transition-all duration-150 ease-in-out group" href="#">
<span className="material-symbols-outlined" data-icon="list_alt">list_alt</span>
<span className="font-label-standard text-label-standard">Event Log</span>
</a>
<a className="flex items-center gap-3 px-4 py-3 text-on-surface-variant hover:text-on-surface hover:bg-surface-container-high transition-all duration-150 ease-in-out group" href="#">
<span className="material-symbols-outlined" data-icon="forum">forum</span>
<span className="font-label-standard text-label-standard">Communication</span>
</a>
<a className="flex items-center gap-3 px-4 py-3 text-on-surface-variant hover:text-on-surface hover:bg-surface-container-high transition-all duration-150 ease-in-out group" href="#">
<span className="material-symbols-outlined" data-icon="warning">warning</span>
<span className="font-label-standard text-label-standard">Alerts</span>
</a>
<a className="flex items-center gap-3 px-4 py-3 text-on-surface-variant hover:text-on-surface hover:bg-surface-container-high transition-all duration-150 ease-in-out group" href="#">
<span className="material-symbols-outlined" data-icon="memory">memory</span>
<span className="font-label-standard text-label-standard">Diagnostics</span>
</a>
{/* Active Tab */}
<a className="flex items-center gap-3 px-4 py-3 bg-surface-container-highest text-primary-fixed-dim border-l-4 border-primary-fixed-dim transition-all duration-150 ease-in-out" href="#">
<span className="material-symbols-outlined" data-icon="account_tree">account_tree</span>
<span className="font-label-standard text-label-standard">Architecture</span>
</a>
<a className="flex items-center gap-3 px-4 py-3 text-on-surface-variant hover:text-on-surface hover:bg-surface-container-high transition-all duration-150 ease-in-out group" href="#">
<span className="material-symbols-outlined" data-icon="settings">settings</span>
<span className="font-label-standard text-label-standard">Settings</span>
</a>
</nav>
<div className="border-t border-outline-variant py-2">
<a className="flex items-center gap-3 px-4 py-3 text-on-surface-variant hover:text-on-surface hover:bg-surface-container-high transition-all duration-150 ease-in-out group" href="#">
<span className="material-symbols-outlined" data-icon="monitor_heart">monitor_heart</span>
<span className="font-label-standard text-label-standard">System Health</span>
</a>
<a className="flex items-center gap-3 px-4 py-3 text-on-surface-variant hover:text-on-surface hover:bg-surface-container-high transition-all duration-150 ease-in-out group" href="#">
<span className="material-symbols-outlined" data-icon="help">help</span>
<span className="font-label-standard text-label-standard">Support</span>
</a>
</div>
</aside>
{/* Main Content Area */}
<main className="flex-1 md:ml-64 relative p-panel-padding bg-background overflow-y-auto">
<div className="max-w-7xl mx-auto h-full flex flex-col">
<header className="mb-section-margin flex justify-between items-end">
<div>
<h1 className="font-telemetry-lg text-telemetry-lg text-primary-fixed-dim uppercase tracking-wider">System Architecture Topography</h1>
<p className="font-telemetry-sm text-telemetry-sm text-on-surface-variant mt-1">Real-time network node mapping and data flow.</p>
</div>
<div className="flex gap-2">
<div className="px-2 py-1 border border-primary-container text-primary-container font-telemetry-sm text-telemetry-sm rounded bg-[#0A0C0E] flex items-center gap-2">
<span className="w-2 h-2 rounded-full bg-primary-container animate-pulse"></span>
                             SYNC: LIVE
                         </div>
</div>
</header>
{/* Architecture Canvas (Bento-inspired, Glassmorphism elements replaced with dark industrial panels) */}
<div className="flex-1 bg-[#0F1115] border border-outline-variant rounded-lg relative overflow-hidden flex flex-col md:flex-row p-6 gap-8">
{/* Background Grid Pattern */}
<div className="absolute inset-0 pointer-events-none opacity-10" style={{backgroundImage: 'radial-gradient(circle, #00daf3 1px, transparent 1px)', backgroundSize: '24px 24px'}}></div>
{/* Left Column: Rovers */}
<div className="w-full md:w-1/3 flex flex-col gap-6 z-10 justify-center">
{/* Rover 01 Panel */}
<div className="bg-[#1A1D24] border border-[#2D323C] rounded-lg p-4 relative" id="node-rover-01">
<div className="absolute -right-3 top-1/2 w-3 h-[1px] bg-primary-container"></div>
<div className="flex justify-between items-start mb-3 border-b border-[#2D323C] pb-2">
<h3 className="font-telemetry-md text-telemetry-md text-on-surface flex items-center gap-2">
<span className="material-symbols-outlined text-primary-fixed-dim" data-icon="precision_manufacturing">precision_manufacturing</span>
                                    ROVER 01
                                </h3>
<span className="font-label-caps text-label-caps text-primary-container border border-primary-container px-1 rounded">ACTIVE</span>
</div>
<div className="bg-[#0A0C0E] border border-[#2D323C] rounded p-3 space-y-2">
<div className="font-telemetry-sm text-telemetry-sm text-on-surface-variant flex justify-between">
<span>Core Compute:</span>
<span className="text-on-surface">Raspberry Pi 5</span>
</div>
<div className="font-telemetry-sm text-telemetry-sm text-on-surface-variant flex justify-between">
<span>Middleware:</span>
<span className="text-primary-fixed-dim">ROS 2 Humble</span>
</div>
{/* Nested Subcomponents */}
<div className="grid grid-cols-2 gap-2 mt-3 pt-3 border-t border-[#2D323C] border-dashed">
<div className="text-center bg-[#1A1D24] border border-[#2D323C] rounded p-1">
<span className="font-label-caps text-label-caps text-on-surface-variant">Nav2 Stack</span>
</div>
<div className="text-center bg-[#1A1D24] border border-[#2D323C] rounded p-1">
<span className="font-label-caps text-label-caps text-on-surface-variant">Lidar Odometry</span>
</div>
<div className="text-center bg-[#1A1D24] border border-[#2D323C] rounded p-1">
<span className="font-label-caps text-label-caps text-on-surface-variant">Motor Ctl</span>
</div>
<div className="text-center bg-[#1A1D24] border border-[#2D323C] rounded p-1">
<span className="font-label-caps text-label-caps text-on-surface-variant">Vision</span>
</div>
</div>
</div>
</div>
{/* Rover 02 Panel (Scalability/Future) */}
<div className="bg-[#1A1D24] border border-[#2D323C] border-dashed rounded-lg p-4 opacity-60" id="node-rover-02">
<div className="absolute -right-3 top-1/2 w-3 h-[1px] bg-[#3b494c] border-dashed"></div>
<div className="flex justify-between items-start mb-3 border-b border-[#2D323C] pb-2">
<h3 className="font-telemetry-md text-telemetry-md text-on-surface-variant flex items-center gap-2">
<span className="material-symbols-outlined" data-icon="precision_manufacturing">precision_manufacturing</span>
                                    ROVER 02
                                </h3>
<span className="font-label-caps text-label-caps text-outline border border-outline px-1 rounded">FUTURE</span>
</div>
<div className="bg-[#0A0C0E] border border-[#2D323C] rounded p-3 text-center">
<span className="font-telemetry-sm text-telemetry-sm text-outline-variant">Awaiting Provisioning</span>
</div>
</div>
</div>
{/* Middle Column: Communications & Gateway */}
<div className="w-full md:w-1/3 flex flex-col gap-6 z-10 justify-center relative">
{/* Communication Layer Link */}
<div className="flex justify-center items-center h-20 relative">
<div className="absolute left-0 w-full h-[2px] bg-primary-fixed-dim top-1/2 opacity-20"></div>
<div className="absolute left-0 w-full h-[2px] bg-primary-fixed-dim top-1/2 overflow-hidden">
<div className="w-1/3 h-full bg-primary-container absolute left-0 animate-[translateX_1.5s_linear_infinite]" style={{boxShadow: '0 0 10px #00e5ff'}}></div>
</div>
<div className="bg-[#0A0C0E] border border-primary-fixed-dim rounded px-4 py-2 z-10 flex items-center gap-2 shadow-[0_0_15px_rgba(0,218,243,0.1)]">
<span className="material-symbols-outlined text-primary-fixed-dim" data-icon="wifi">wifi</span>
<span className="font-telemetry-sm text-telemetry-sm text-primary-fixed-dim">DDS / Wi-Fi Mesh</span>
</div>
</div>
{/* Surface Gateway */}
<div className="bg-[#1A1D24] border border-[#2D323C] rounded-lg p-4 relative" id="node-gateway">
<div className="absolute -left-3 top-[30%] w-3 h-[1px] bg-primary-container"></div>
<div className="absolute -left-3 top-[70%] w-3 h-[1px] bg-[#3b494c] border-dashed"></div>
<div className="absolute -right-3 top-1/2 w-3 h-[1px] bg-primary-container"></div>
<div className="flex justify-between items-start mb-3 border-b border-[#2D323C] pb-2">
<h3 className="font-telemetry-md text-telemetry-md text-on-surface flex items-center gap-2">
<span className="material-symbols-outlined text-secondary-fixed-dim" data-icon="router">router</span>
                                    SURFACE GATEWAY
                                </h3>
</div>
<div className="bg-[#0A0C0E] border border-[#2D323C] rounded p-3">
<div className="flex flex-col gap-2">
<div className="flex justify-between items-center border-b border-[#1A1D24] pb-1">
<span className="font-telemetry-sm text-telemetry-sm text-on-surface-variant">VPN Tunnel:</span>
<span className="font-telemetry-sm text-telemetry-sm text-primary-fixed-dim">SECURE</span>
</div>
<div className="flex justify-between items-center border-b border-[#1A1D24] pb-1">
<span className="font-telemetry-sm text-telemetry-sm text-on-surface-variant">Bandwidth:</span>
<div className="flex items-center gap-2">
<div className="w-16 h-1 bg-[#1A1D24] rounded-full overflow-hidden">
<div className="w-3/4 h-full bg-primary-fixed-dim"></div>
</div>
<span className="font-telemetry-sm text-telemetry-sm text-on-surface">45 Mbps</span>
</div>
</div>
<div className="flex justify-between items-center">
<span className="font-telemetry-sm text-telemetry-sm text-on-surface-variant">QoS Priority:</span>
<span className="font-telemetry-sm text-telemetry-sm text-secondary-fixed-dim">TELEMETRY</span>
</div>
</div>
</div>
</div>
</div>
{/* Right Column: Central Nodes */}
<div className="w-full md:w-1/3 flex flex-col gap-6 z-10 justify-center">
{/* Shared World Model */}
<div className="bg-[#1A1D24] border border-[#2D323C] rounded-lg p-4 relative" id="node-world-model">
<div className="absolute -left-3 top-1/2 w-3 h-[1px] bg-primary-container"></div>
<div className="flex justify-center items-center mb-3">
<h3 className="font-telemetry-md text-telemetry-md text-on-surface flex flex-col items-center gap-2">
<span className="material-symbols-outlined text-tertiary-fixed-dim text-3xl" data-icon="public">public</span>
                                    SHARED MINE WORLD MODEL
                                </h3>
</div>
<div className="bg-[#0A0C0E] border border-[#2D323C] rounded p-4 flex flex-col items-center justify-center min-h-[120px] relative overflow-hidden">
{/* Simple structural animation placeholder mimicking 3D mapping data */}
<div className="absolute inset-0 opacity-20 flex items-center justify-center">
<div className="w-16 h-16 border-2 border-tertiary-fixed-dim rounded-full animate-ping"></div>
<div className="absolute w-24 h-24 border border-tertiary-fixed-dim rounded-full animate-spin" style={{animationDuration: '4s'}}></div>
</div>
<div className="z-10 text-center">
<div className="font-telemetry-lg text-telemetry-lg text-on-surface">14.2 GB</div>
<div className="font-label-caps text-label-caps text-on-surface-variant">Global Map Data</div>
</div>
</div>
</div>
{/* Mission Control */}
<div className="bg-[#1A1D24] border border-[#2D323C] rounded-lg p-4 relative" id="node-mission-control">
<div className="absolute -left-[50px] top-1/2 w-[50px] h-[1px] bg-[#3b494c] -z-10"></div> {/* Connecting line to Gateway logic flow */}
<div className="flex justify-between items-start mb-3 border-b border-[#2D323C] pb-2">
<h3 className="font-telemetry-md text-telemetry-md text-on-surface flex items-center gap-2">
<span className="material-symbols-outlined text-primary" data-icon="monitor">monitor</span>
                                    MISSION CONTROL
                                </h3>
</div>
<div className="bg-[#0A0C0E] border border-[#2D323C] rounded p-3">
<div className="grid grid-cols-2 gap-2">
<div className="bg-[#1A1D24] border border-[#2D323C] rounded p-2 text-center hover:border-primary-fixed-dim transition-colors cursor-pointer">
<span className="material-symbols-outlined text-on-surface-variant text-sm block mb-1" data-icon="analytics">analytics</span>
<span className="font-label-caps text-label-caps text-on-surface">Operator UI</span>
</div>
<div className="bg-[#1A1D24] border border-[#2D323C] rounded p-2 text-center hover:border-primary-fixed-dim transition-colors cursor-pointer">
<span className="material-symbols-outlined text-on-surface-variant text-sm block mb-1" data-icon="storage">storage</span>
<span className="font-label-caps text-label-caps text-on-surface">Data Store</span>
</div>
</div>
</div>
</div>
</div>
</div>
</div>
</main>
</div>


    </>
  );
}
