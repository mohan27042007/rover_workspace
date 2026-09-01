import React from 'react';

export default function Mission() {
  return (
    <>
      
{/* TopAppBar */}
<header className="flex justify-between items-center w-full px-gutter h-12 z-50 bg-surface-container-low border-b border-outline-variant shrink-0">
<div className="flex items-center gap-6 h-full">
<div className="font-telemetry-lg text-telemetry-lg font-bold text-primary-fixed-dim">HITL-AAMR</div>
<nav className="hidden md:flex h-full items-end gap-6">
{/* 'Control' is conceptually active for Mission Management if top-level */}
<a className="text-primary-fixed-dim border-b-2 border-primary-fixed-dim pb-1 font-label-standard text-label-standard hover:bg-surface-container-highest transition-colors active:scale-95 duration-75" href="#">Control</a>
<a className="text-on-surface-variant font-label-standard text-label-standard pb-1 hover:bg-surface-container-highest transition-colors active:scale-95 duration-75" href="#">Map</a>
<a className="text-on-surface-variant font-label-standard text-label-standard pb-1 hover:bg-surface-container-highest transition-colors active:scale-95 duration-75" href="#">Log</a>
<a className="text-on-surface-variant font-label-standard text-label-standard pb-1 hover:bg-surface-container-highest transition-colors active:scale-95 duration-75" href="#">Comms</a>
<a className="text-on-surface-variant font-label-standard text-label-standard pb-1 hover:bg-surface-container-highest transition-colors active:scale-95 duration-75" href="#">Alerts</a>
<a className="text-on-surface-variant font-label-standard text-label-standard pb-1 hover:bg-surface-container-highest transition-colors active:scale-95 duration-75" href="#">Settings</a>
</nav>
</div>
<div className="flex items-center gap-4">
<div className="flex items-center gap-2 text-on-surface-variant">
<span className="material-symbols-outlined text-[18px]">signal_cellular_alt</span>
<span className="material-symbols-outlined text-[18px]">battery_charging_full</span>
<span className="material-symbols-outlined text-[18px]">timer</span>
</div>
<div className="font-telemetry-sm text-telemetry-sm text-on-surface border border-outline-variant px-2 py-1 bg-surface-container-highest rounded-DEFAULT">
                ROVER 01
            </div>
<button className="bg-error-container text-on-error-container border border-error font-telemetry-md text-telemetry-md font-bold px-4 py-1 rounded-DEFAULT hover:bg-error hover:text-on-error transition-colors flex items-center gap-2 active:scale-95">
<span className="material-symbols-outlined" style={{fontVariationSettings: '\'FILL\' 1'}}>warning</span>
                E-STOP
            </button>
</div>
</header>
<div className="flex flex-1 overflow-hidden relative">
{/* SideNavBar */}
<nav className="hidden md:flex flex-col w-64 bg-surface-dim border-r border-outline-variant z-40 h-full shrink-0 transition-all duration-150 ease-in-out">
<div className="p-4 border-b border-outline-variant flex flex-col gap-1">
<div className="font-telemetry-md text-telemetry-md text-primary">OP-0142</div>
<div className="font-telemetry-sm text-telemetry-sm text-on-surface-variant">Sector 7G Rescue</div>
</div>
<div className="flex-1 overflow-y-auto py-2">
<a className="flex items-center gap-3 px-4 py-3 text-on-surface-variant hover:text-on-surface hover:bg-surface-container-high font-label-standard text-label-standard" href="#">
<span className="material-symbols-outlined">dashboard</span>
                    Mission Control
                </a>
{/* Active State */}
<a className="flex items-center gap-3 px-4 py-3 bg-surface-container-highest text-primary-fixed-dim border-l-4 border-primary-fixed-dim font-label-standard text-label-standard" href="#">
<span className="material-symbols-outlined">assignment</span>
                    Mission
                </a>
<a className="flex items-center gap-3 px-4 py-3 text-on-surface-variant hover:text-on-surface hover:bg-surface-container-high font-label-standard text-label-standard" href="#">
<span className="material-symbols-outlined">map</span>
                    Map
                </a>
<a className="flex items-center gap-3 px-4 py-3 text-on-surface-variant hover:text-on-surface hover:bg-surface-container-high font-label-standard text-label-standard" href="#">
<span className="material-symbols-outlined">list_alt</span>
                    Event Log
                </a>
<a className="flex items-center gap-3 px-4 py-3 text-on-surface-variant hover:text-on-surface hover:bg-surface-container-high font-label-standard text-label-standard" href="#">
<span className="material-symbols-outlined">forum</span>
                    Communication
                </a>
<a className="flex items-center gap-3 px-4 py-3 text-on-surface-variant hover:text-on-surface hover:bg-surface-container-high font-label-standard text-label-standard" href="#">
<span className="material-symbols-outlined">warning</span>
                    Alerts
                </a>
<a className="flex items-center gap-3 px-4 py-3 text-on-surface-variant hover:text-on-surface hover:bg-surface-container-high font-label-standard text-label-standard" href="#">
<span className="material-symbols-outlined">memory</span>
                    Diagnostics
                </a>
<a className="flex items-center gap-3 px-4 py-3 text-on-surface-variant hover:text-on-surface hover:bg-surface-container-high font-label-standard text-label-standard" href="#">
<span className="material-symbols-outlined">account_tree</span>
                    Architecture
                </a>
<a className="flex items-center gap-3 px-4 py-3 text-on-surface-variant hover:text-on-surface hover:bg-surface-container-high font-label-standard text-label-standard" href="#">
<span className="material-symbols-outlined">settings</span>
                    Settings
                </a>
</div>
<div className="mt-auto border-t border-outline-variant py-2">
<a className="flex items-center gap-3 px-4 py-2 text-on-surface-variant hover:text-on-surface hover:bg-surface-container-high font-label-standard text-label-standard" href="#">
<span className="material-symbols-outlined">monitor_heart</span>
                    System Health
                </a>
<a className="flex items-center gap-3 px-4 py-2 text-on-surface-variant hover:text-on-surface hover:bg-surface-container-high font-label-standard text-label-standard" href="#">
<span className="material-symbols-outlined">help</span>
                    Support
                </a>
</div>
</nav>
{/* Main Content Canvas */}
<main className="flex-1 bg-background p-section-margin overflow-y-auto flex flex-col gap-gutter">
{/* Context Header */}
<div className="flex items-end justify-between border-b border-outline-variant pb-2 mb-2">
<div>
<h1 className="font-telemetry-lg text-telemetry-lg text-primary uppercase">Mission Management</h1>
<div className="font-telemetry-sm text-telemetry-sm text-on-surface-variant mt-1 flex items-center gap-2">
<span className="inline-block w-2 h-2 rounded-full bg-primary-container shadow-[0_0_8px_rgba(0,229,255,0.6)]"></span>
                        LIVE TELEMETRY FEED
                    </div>
</div>
</div>
{/* Bento Grid Layout */}
<div className="grid grid-cols-1 md:grid-cols-12 gap-gutter">
{/* SUMMARY PANEL */}
<div className="md:col-span-8 bg-surface-container-low border border-outline-variant rounded-DEFAULT flex flex-col">
<div className="px-panel-padding py-2 border-b border-outline-variant flex items-center gap-2 bg-surface-container-highest">
<span className="material-symbols-outlined text-[16px] text-primary-fixed-dim">analytics</span>
<h2 className="font-label-caps text-label-caps text-primary-fixed-dim tracking-widest uppercase">Mission Summary</h2>
</div>
<div className="p-panel-padding grid grid-cols-2 md:grid-cols-4 gap-gutter flex-1">
{/* Stat Block */}
<div className="bg-surface-container-lowest border border-outline-variant p-2 rounded-DEFAULT flex flex-col justify-center">
<span className="font-label-caps text-label-caps text-on-surface-variant mb-1">STATUS</span>
<span className="font-telemetry-md text-telemetry-md text-primary-container">Mission Active</span>
</div>
{/* Stat Block */}
<div className="bg-surface-container-lowest border border-outline-variant p-2 rounded-DEFAULT flex flex-col justify-center">
<span className="font-label-caps text-label-caps text-on-surface-variant mb-1">ELAPSED TIME (T+)</span>
<span className="font-telemetry-md text-telemetry-md text-on-surface">04:22:15</span>
</div>
{/* Stat Block */}
<div className="bg-surface-container-lowest border border-outline-variant p-2 rounded-DEFAULT flex flex-col justify-center">
<span className="font-label-caps text-label-caps text-on-surface-variant mb-1">ASSET</span>
<span className="font-telemetry-md text-telemetry-md text-secondary-fixed">Rover 01</span>
</div>
{/* Stat Block */}
<div className="bg-surface-container-lowest border border-outline-variant p-2 rounded-DEFAULT flex flex-col justify-center">
<span className="font-label-caps text-label-caps text-on-surface-variant mb-1">OP MODE / TASK</span>
<div className="font-telemetry-sm text-telemetry-sm text-on-surface flex flex-col">
<span>Autonomous</span>
<span className="text-on-surface-variant">'Exploration'</span>
</div>
</div>
</div>
</div>
{/* CONTROLS PANEL */}
<div className="md:col-span-4 bg-surface-container-low border border-outline-variant rounded-DEFAULT flex flex-col">
<div className="px-panel-padding py-2 border-b border-outline-variant flex items-center gap-2 bg-surface-container-highest">
<span className="material-symbols-outlined text-[16px] text-primary-fixed-dim">gamepad</span>
<h2 className="font-label-caps text-label-caps text-primary-fixed-dim tracking-widest uppercase">Command override</h2>
</div>
<div className="p-panel-padding flex flex-col gap-2 flex-1 justify-center">
<button className="w-full bg-primary-fixed-variant text-on-primary-fixed-variant border border-primary-container font-telemetry-md text-telemetry-md py-2 rounded-DEFAULT hover:bg-primary-container hover:text-on-primary-container transition-colors active:scale-[0.98] flex justify-center items-center gap-2">
<span className="material-symbols-outlined text-[20px]">play_arrow</span>
                            RESUME
                        </button>
<button className="w-full bg-surface-container-lowest text-secondary-container border border-secondary-container font-telemetry-md text-telemetry-md py-2 rounded-DEFAULT hover:bg-secondary-container hover:text-on-secondary-container transition-colors active:scale-[0.98] flex justify-center items-center gap-2">
<span className="material-symbols-outlined text-[20px]">pause</span>
                            HOLD POSITION
                        </button>
<button className="w-full bg-surface-container-lowest text-on-surface border border-outline-variant font-telemetry-md text-telemetry-md py-2 rounded-DEFAULT hover:bg-surface-container-highest transition-colors active:scale-[0.98] flex justify-center items-center gap-2">
<span className="material-symbols-outlined text-[20px]">home</span>
                            RETURN TO BASE
                        </button>
</div>
</div>
{/* WAYPOINT TABLE PANEL */}
<div className="md:col-span-12 bg-surface-container-low border border-outline-variant rounded-DEFAULT flex flex-col mt-2 overflow-hidden">
<div className="px-panel-padding py-2 border-b border-outline-variant flex items-center justify-between bg-surface-container-highest">
<div className="flex items-center gap-2">
<span className="material-symbols-outlined text-[16px] text-primary-fixed-dim">route</span>
<h2 className="font-label-caps text-label-caps text-primary-fixed-dim tracking-widest uppercase">Waypoint Sequence</h2>
</div>
<span className="font-telemetry-sm text-telemetry-sm text-on-surface-variant">4 WAYPOINTS LOADED</span>
</div>
<div className="overflow-x-auto">
<table className="w-full text-left border-collapse">
<thead>
<tr className="bg-surface-container-lowest border-b border-outline-variant">
<th className="py-2 px-4 font-label-caps text-label-caps text-on-surface-variant w-24">WP ID</th>
<th className="py-2 px-4 font-label-caps text-label-caps text-on-surface-variant">STATUS</th>
<th className="py-2 px-4 font-label-caps text-label-caps text-on-surface-variant text-right">DIST (m)</th>
<th className="py-2 px-4 font-label-caps text-label-caps text-on-surface-variant text-right">RISK LEVEL</th>
</tr>
</thead>
<tbody className="font-telemetry-sm text-telemetry-sm">
{/* Row 1 */}
<tr className="border-b border-outline-variant/50 hover:bg-surface-container-high transition-colors">
<td className="py-3 px-4 text-on-surface font-bold">WP-01</td>
<td className="py-3 px-4">
<div className="inline-flex items-center gap-1.5 text-primary-container border border-primary-container/30 bg-primary-container/10 px-2 py-0.5 rounded-sm">
<span className="material-symbols-outlined text-[14px]">check_circle</span>
                                            Reached
                                        </div>
</td>
<td className="py-3 px-4 text-right text-on-surface-variant">120.0</td>
<td className="py-3 px-4 text-right text-primary-container">Low</td>
</tr>
{/* Row 2 (Active) */}
<tr className="border-b border-outline-variant/50 bg-surface-container-highest relative">
<td className="py-3 px-4 text-primary-fixed-dim font-bold flex items-center gap-2">
<span className="absolute left-0 top-0 bottom-0 w-1 bg-primary-fixed-dim"></span>
                                        WP-02
                                    </td>
<td className="py-3 px-4">
<div className="inline-flex items-center gap-1.5 text-secondary-container border border-secondary-container/50 bg-secondary-container/10 px-2 py-0.5 rounded-sm animate-pulse">
<span className="material-symbols-outlined text-[14px]">my_location</span>
                                            Active
                                        </div>
</td>
<td className="py-3 px-4 text-right text-on-surface font-bold">45.2</td>
<td className="py-3 px-4 text-right text-secondary-container font-bold flex justify-end items-center gap-1">
<span className="material-symbols-outlined text-[14px]">warning</span>
                                        Caution
                                    </td>
</tr>
{/* Row 3 */}
<tr className="border-b border-outline-variant/50 hover:bg-surface-container-high transition-colors text-on-surface-variant">
<td className="py-3 px-4">WP-03</td>
<td className="py-3 px-4">
<div className="inline-flex items-center gap-1.5 text-on-surface-variant border border-outline-variant px-2 py-0.5 rounded-sm">
<span className="material-symbols-outlined text-[14px]">schedule</span>
                                            Pending
                                        </div>
</td>
<td className="py-3 px-4 text-right">210.5</td>
<td className="py-3 px-4 text-right">Low</td>
</tr>
{/* Row 4 */}
<tr className="hover:bg-surface-container-high transition-colors text-on-surface-variant">
<td className="py-3 px-4">WP-04</td>
<td className="py-3 px-4">
<div className="inline-flex items-center gap-1.5 text-on-surface-variant border border-outline-variant px-2 py-0.5 rounded-sm">
<span className="material-symbols-outlined text-[14px]">schedule</span>
                                            Pending
                                        </div>
</td>
<td className="py-3 px-4 text-right">500.0</td>
<td className="py-3 px-4 text-right text-secondary-container">Caution</td>
</tr>
</tbody>
</table>
</div>
</div>
{/* DECORATIVE / MAP CONTEXT PANEL (to satisfy image requirements with high-end tech aesthetic) */}
<div className="md:col-span-12 h-64 border border-outline-variant rounded-DEFAULT overflow-hidden relative group mt-2">
<div className="w-full h-full bg-cover bg-center absolute inset-0 opacity-40 grayscale group-hover:grayscale-0 group-hover:opacity-60 transition-all duration-500" data-alt="A high-contrast, minimalist digital terrain map display in dark mode. The map shows topographic contour lines in muted cyan on a deep black background. Small glowing geometric markers indicate waypoints. The lighting is harsh and technical, mimicking a specialized industrial monitor. The aesthetic is strictly engineering minimalism, highly data-dense, and utilitarian without any decorative illustrations." data-location="Mars Jezero Crater" style={{backgroundImage: 'url(\'https://www.gstatic.com/labs-code/stitch/stitch-placeholder-300x300.svg\')'}}></div>
<div className="absolute inset-0 bg-gradient-to-t from-background via-transparent to-transparent"></div>
{/* Overlay UI on Map */}
<div className="absolute bottom-4 left-4 flex gap-4">
<div className="bg-surface-container-lowest/80 backdrop-blur-sm border border-outline-variant p-2 rounded-DEFAULT flex flex-col">
<span className="font-label-caps text-label-caps text-on-surface-variant">LAT/LON</span>
<span className="font-telemetry-sm text-telemetry-sm text-primary-fixed-dim">18.38 N, 77.58 E</span>
</div>
<div className="bg-surface-container-lowest/80 backdrop-blur-sm border border-outline-variant p-2 rounded-DEFAULT flex flex-col">
<span className="font-label-caps text-label-caps text-on-surface-variant">SIGNAL</span>
<span className="font-telemetry-sm text-telemetry-sm text-primary-fixed-dim">98% STABLE</span>
</div>
</div>
<div className="absolute top-4 right-4 bg-surface-container-lowest/80 backdrop-blur-sm border border-outline-variant p-1 px-2 rounded-DEFAULT flex items-center gap-2">
<span className="w-2 h-2 rounded-full bg-error animate-pulse"></span>
<span className="font-telemetry-sm text-telemetry-sm text-error uppercase">Recording</span>
</div>
</div>
</div>
</main>
</div>

    </>
  );
}
