---
name: AAMR Console
colors:
  surface: '#f7faf6'
  surface-dim: '#d8dbd7'
  surface-bright: '#f7faf6'
  surface-container-lowest: '#ffffff'
  surface-container-low: '#f1f4f0'
  surface-container: '#ecefea'
  surface-container-high: '#e6e9e5'
  surface-container-highest: '#e0e3df'
  on-surface: '#181c1a'
  on-surface-variant: '#454555'
  inverse-surface: '#2d312f'
  inverse-on-surface: '#eff2ed'
  outline: '#767686'
  outline-variant: '#c6c5d7'
  surface-tint: '#4349dd'
  primary: '#030097'
  on-primary: '#ffffff'
  primary-container: '#1c1fbf'
  on-primary-container: '#9da3ff'
  inverse-primary: '#bfc2ff'
  secondary: '#5d5f5d'
  on-secondary: '#ffffff'
  secondary-container: '#e2e3e0'
  on-secondary-container: '#636563'
  tertiary: '#5b0002'
  on-tertiary: '#ffffff'
  tertiary-container: '#850004'
  on-tertiary-container: '#ff897a'
  error: '#ba1a1a'
  on-error: '#ffffff'
  error-container: '#ffdad6'
  on-error-container: '#93000a'
  primary-fixed: '#e0e0ff'
  primary-fixed-dim: '#bfc2ff'
  on-primary-fixed: '#02006e'
  on-primary-fixed-variant: '#272bc6'
  secondary-fixed: '#e2e3e0'
  secondary-fixed-dim: '#c6c7c4'
  on-secondary-fixed: '#1a1c1b'
  on-secondary-fixed-variant: '#454745'
  tertiary-fixed: '#ffdad5'
  tertiary-fixed-dim: '#ffb4aa'
  on-tertiary-fixed: '#410001'
  on-tertiary-fixed-variant: '#910809'
  background: '#f7faf6'
  on-background: '#181c1a'
  surface-variant: '#e0e3df'
typography:
  display-hero:
    fontFamily: Fraunces
    fontSize: 56px
    fontWeight: '500'
    lineHeight: 56px
    letterSpacing: -0.01em
  display-lg:
    fontFamily: Fraunces
    fontSize: 28px
    fontWeight: '500'
    lineHeight: 34px
    letterSpacing: -0.01em
  display-md:
    fontFamily: Fraunces
    fontSize: 20px
    fontWeight: '500'
    lineHeight: 26px
    letterSpacing: 0em
  telemetry-lg:
    fontFamily: JetBrains Mono
    fontSize: 32px
    fontWeight: '500'
    lineHeight: 36px
    letterSpacing: -0.01em
  telemetry-md:
    fontFamily: JetBrains Mono
    fontSize: 16px
    fontWeight: '500'
    lineHeight: 22px
    letterSpacing: 0em
  telemetry-sm:
    fontFamily: JetBrains Mono
    fontSize: 12px
    fontWeight: '400'
    lineHeight: 16px
    letterSpacing: 0.01em
  label:
    fontFamily: JetBrains Mono
    fontSize: 11px
    fontWeight: '500'
    lineHeight: 14px
    letterSpacing: 0.02em
  body-reading:
    fontFamily: Lora
    fontSize: 15px
    fontWeight: '400'
    lineHeight: 22px
    letterSpacing: 0em
  body-small:
    fontFamily: Lora
    fontSize: 13px
    fontWeight: '400'
    lineHeight: 18px
    letterSpacing: 0em
rounded:
  sm: 0.125rem
  DEFAULT: 0.25rem
  md: 0.375rem
  lg: 0.5rem
  xl: 0.75rem
  full: 9999px
spacing:
  unit: 4px
  gutter: 8px
  panel-padding: 12px
  section-margin: 16px
  grid-columns: '12'
---

# AAMR Console — Design System

## 1. Design Intent

AAMR Console is a mission-control interface for supervising an underground mine-rescue rover: a machine sent into collapsed or unstable tunnels to find survivors, map hazards, and report gas conditions before a human crew goes in.

The console is used in a trailer or command vehicle, often for hours at a stretch, by someone who needs to read a gas reading or a tunnel offset at a glance without hunting for it. The design's job is not to look impressive — it's to be trustworthy under pressure, at 3 a.m., on a laptop with a slightly dirty screen.

**Core principle:** make what's dangerous or urgent visually loud, and make everything else visually quiet. Almost nothing on this screen should be decorative.

Priority order the layout must respect:
1. Safety (gas, structural, breathable air)
2. Spatial awareness (where the rover is, what's around it)
3. Environmental readings
4. Rover state (battery, motors, comms link)
5. Communication with the crew
6. Manual control
7. Diagnostics
8. Historical log / incident record

The interface should feel like an actual engineering workstation — closer to a mine surveyor's drafting table than a SaaS dashboard, a sci-fi HUD, or a consumer app.

---

## 2. Where the Visual Language Comes From

Two real-world references anchor every decision below, so choices trace back to the subject instead of to "what dashboards usually look like":

- **Mine survey drafting.** Underground surveys are drawn in blue or black ink on buff/grey paper — thin, precise linework, no ornament, numbers that have to be read correctly the first time. This is where the ultramarine interaction color and the hairline-outline module system come from.
- **Underground mine safety signage.** Hazard color in a mine is a strict, learned code (used for gas alarms, refuge chamber markers, escapeway signs) — not a design flourish. Amber and red are reserved on this console the same way: they mean something specific, and they never appear as background wash or brand color.

Avoid anything that reads as: a SaaS analytics product, a futuristic sci-fi HUD, a game UI, or a generic "AI-generated tech" landing page. No gradient glows, no glassmorphism, no soft drop shadows, no all-corners-rounded card grid.

---

## 3. Color System

The palette is deliberately narrow. Every color beyond neutral ink-on-paper has to earn its place.

### Base surfaces — the drafting table
```
background            #F7F7F4   page background, slightly warm stone-grey (not paper-cream)
surface               #FFFFFF   module face
surface-subtle        #F1F2EF   nested panel / table row
surface-muted         #E9EBE8   input fields, inactive tabs
surface-inset         #E5E7E4   recessed areas (map viewport frame)
surface-disabled      #D9DCDA   disabled controls
```

### Ink
```
ink-primary    #191C1B   primary text, readouts
ink-secondary  #4B4F4C   secondary text, field labels
ink-muted      #6B706C   timestamps, metadata, placeholder text
outline        #C9CCC7   default module border / divider
outline-strong #9BA09B   focused or emphasized border
```

### Interaction — blueprint ink
```
primary        #1C1FBF   links, active nav, primary buttons, selected map layer
primary-strong #0002BB   hover / pressed state
primary-tint   #E7E7FF   selected-row background, focus ring fill
on-primary     #FFFFFF   text/icons on primary fill
```
This is the only saturated color used for anything that isn't a hazard state. It should feel like ink, not like a brand.

### Status — restrained, functional only
```
critical  #B3261E  on  critical-bg #FBE9E7   gas alarm, structural failure, lost link
caution   #8A5A00  on  caution-bg  #FFF3D6   elevated reading, degraded signal, low battery
nominal   #1F6B4A  on  nominal-bg  #E3F1E9   confirmed-safe, connected, in range
offline   #5B5F5C  on  offline-bg  #EBECEA   sensor/system not reporting
```
**Rule:** status color fills a small tag or a 3px left border, never an entire panel or card. A whole tunnel map does not turn red — the one sensor reading that's out of range does. Critical states may additionally use a 1px critical-colored module border, reserved for genuinely active alarms, not for anything "important."

---

## 4. Typography

Three families, each doing one job — nothing decorative is added on top:

| Role | Family | Used for |
|---|---|---|
| Display serif | **Fraunces**, weight 500 | Section titles, module headers, the rover name, report headings |
| Telemetry mono | **JetBrains Mono** | Every number: depth, gas ppm, coordinates, battery %, timestamps, IDs |
| Reading serif | **Lora** | Incident notes, comms transcript, longer free text |

Fraunces gives the console an engineering-editorial character instead of a generic dashboard sans. JetBrains Mono is used specifically because tabular figures must line up in a column of readings — this is functional, not stylistic. Lora is reserved for anything meant to be *read*, like a log entry or a radio transcript, where a text serif is easier on the eyes than mono or a display face over several lines.

Do not introduce a fourth family (e.g., a generic UI sans) for buttons or nav — set short interface labels in JetBrains Mono at the `label` size instead; it already reads as a UI face at 11–12px and keeps the system honest.

Scale (see frontmatter `typography` block for exact values): `display-hero` is reserved for one number per screen — the rover's current depth or distance from entry — never used decoratively. `display-lg` / `display-md` are section and module titles. `telemetry-lg/md/sm` cover the readout hierarchy. `label` is for field names and tab labels — set in sentence case, not tracked-out caps. `body-reading` / `body-small` are for prose.

---

## 5. Layout

### Grid
12-column grid, 4px base unit, 8px gutter, 12px panel padding, 16px section margin. Left-aligned throughout — nothing on this console is centered for effect; centering is reserved for true modal/alert states that need the eye to land in one place.

### Structure
The map is the hero, not a headline. The most characteristic thing in this operator's world is knowing exactly where the rover is and what's near it — so the spatial view gets the largest, most central position on first load, the way a survey map would dominate a table.

```
┌─────────────────────────────────────────────────────────────────┐
│ AAMR · UNIT 04     LINK ● 210ms      O2 20.6%   CH4 0.0%   ⚠ 0  │  header: identity · comms · top-line safety
├───────────┬─────────────────────────────────────┬───────────────┤
│ NAV       │                                     │ ENVIRONMENT   │
│ ─────     │        TUNNEL MAP / SPATIAL VIEW     │ ───────────   │
│ Map       │        (primary hero)                │ O2  CH4  CO   │
│ Sensors   │                                     │ temp  humid   │
│ Controls  │                                     │               │
│ Comms     │                                     ├───────────────┤
│ Log       │                                     │ ROVER STATE   │
│           │                                     │ battery, drive│
├───────────┴─────────────────────────────────────┴───────────────┤
│ ALERTS & LOG  — most recent event first, timestamped, monospace  │
└─────────────────────────────────────────────────────────────────┘
```

- **Header** carries only what must be visible at all times: unit ID, comms link quality, and the two or three safety readings that would justify an immediate abort. Nothing else.
- **Left rail** is plain text navigation, not icon buttons — this is a workstation someone learns once and uses for hours, not a product someone browses.
- **Center** is the spatial view. It gets an inset frame (`surface-inset`) so it visually reads as a viewport, not a card.
- **Right rail** stacks compact rectangular modules (environment, rover state) — thin 1px `outline` borders, `rounded-DEFAULT` (3px) corners, a mono module header on `surface-subtle`. No shadows; depth is communicated by the inset/surface hierarchy, not by elevation effects.
- **Bottom strip** is the log — append-only, monospace timestamps, oldest events fade to `ink-muted`.

---

## 6. Components

- **Module frame** — 1px `outline` border, 3px radius, `surface` fill, small mono label in `ink-secondary` on a `surface-subtle` header strip. This is the one repeating shape in the system; keep it exactly the same everywhere so operators stop noticing the frame and only see the data.
- **Status tag** — small rectangle (not a pill), `label` type, colored per the status table above. Text + background pair, always both, never color alone (color-blind safe).
- **Data readout** — a `telemetry` value paired with a small `label` underneath for the unit (`ppm`, `m`, `%`), left-aligned as a pair, not centered.
- **Alert banner** — a 3px left border in the status color, `ink-primary` text, `surface` background. Full-bleed colored banners are reserved for a genuine active critical alarm only.
- **Buttons** — rectangular, 3px radius, `primary` fill with `on-primary` text for the primary action; secondary actions are outline-only, `primary` text on `surface`. No icon-only buttons for anything safety-relevant — always paired with a mono label.

## 7. Motion

Motion is informational, not decorative. A status tag transitioning from nominal to caution gets a single 150ms color cross-fade — no bounce, no scale. A new log/alert entry enters by appearing at the top of the list with a brief background highlight that fades over ~800ms, so an operator glancing back at the screen can tell what's new. No hover animation on modules, no scroll-triggered reveals — this interface is read under stress, not scrolled through casually.

## 8. What to avoid

- No warm-cream + terracotta "AI generated" palette, no near-black + neon accent palette
- No identical rounded cards with a uniform soft drop-shadow
- No tracked-out ALL-CAPS eyebrows above every heading, no `→` on buttons/links, no meta strings joined with `·`
- No gradients, glassmorphism, or glow effects
- No color used decoratively — every non-neutral color on screen must map to something in the status table or be `primary`