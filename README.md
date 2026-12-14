---
title: UB Smart Bus Tracker
emoji: 🚌
colorFrom: blue
colorTo: indigo
sdk: docker
app_port: 7860
pinned: false
---

# UB Smart Bus — Personal Real-Time Transit Tracker (PWA)

A real-time Ulaanbaatar public transit tracker & Progressive Web App (PWA) connecting directly to the UB Smart Bus binary TCP server (`app.uscc.mn:63002`), with road-following OSRM polylines, outbound/return direction filtering, live operating schedules (`05/25 → 05/26`), nearby stops search, and multi-route tracking.

## Features
- **Live Bus Positions (`05/17` ver=4 → `05/18`)**: Fetches real-time active buses across all 140 UB routes with a shared persistent TCP client and 5-second per-route RAM cache.
- **Road-Following Polylines (OSRM)**: Automatically snaps both outbound and return routes (plus en-route buses) to real Ulaanbaatar roads with persistent disk caching.
- **Outbound / Return Direction Switcher**: Geometrically detects each route's turnaround terminus so you can view `⇄ Both`, `→ Явах`, or `← Буцах` independently.
- **Operating Hours & Headway (`05/25 → 05/26`)**: Shows first/last bus times and interval minutes per route.
- **Nearby Stops (`GET /stops/nearby`)**: Find stops within 300m–1.5km via GPS, map center, or map click and add serving routes with one tap.
- **Installable Mobile PWA**: Add to Home Screen on iPhone Safari or Android Chrome for a full-screen mobile app experience.

## Local Quick Start
```bash
pip install -r requirements.txt
uvicorn api:app --host 127.0.0.1 --port 8000
```
Open `http://127.0.0.1:8000` in your browser.
