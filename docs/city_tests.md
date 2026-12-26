Smoke test, 2026-12-25 and 26: 40 s headless autopilot trial per map, CARLA 0.9.16 at Epic, 50 Hz, on lin5080-2 (RTX 5080), with the real-world scenery, terrain and bus lines; a view saved every 10 s by a light camera (--light-frames).

| Map | Continent | Size | Traffic | Lane links | Buildings | Building heights | Relief (m) | Scenery meshes | Bus lines (with timetable) | SUMO vehicles shown | Real-time factor | Left road | Stuck | Put back on lane | Collisions | Result |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 🇳🇱&nbsp;Eindhoven | Europe | medium | right | 2320 | 2977 | 3dbag | 11 | 21757 | 50 (38) | 71 | 0.744 | 0 | 0 | 0 | 0 | ok |
| 🇪🇬&nbsp;Cairo&nbsp;(Tahrir) | Africa | large | right | 3776 | 1288 | overture | 66 | 12066 | – | 5 | 0.901 | 5 | 0 | 0 | 0 | ok |
| 🇷🇼&nbsp;Kigali | Africa | medium | right | 1510 | 2956 | overture | 188 | 17783 | 18 (0) | 11 | 0.982 | 0 | 0 | 0 | 0 | ok |
| 🇿🇦&nbsp;Stellenbosch | Africa | small | left | 1740 | 1692 | overture | 32 | 12769 | – | 12 | 0.986 | 0 | 0 | 0 | 0 | ok |
| 🇳🇬&nbsp;Lagos&nbsp;(Lagos&nbsp;Island) | Africa | large | right | 3335 | 3698 | overture | 48 | 8778 | – | 5 | 0.929 | 0 | 0 | 0 | 0 | ok |
| 🇰🇪&nbsp;Nairobi&nbsp;(CBD) | Africa | large | left | 1460 | 1207 | overture | 77 | 17324 | 19 (0) | 8 | 0.98 | 0 | 0 | 0 | 0 | ok |
| 🇯🇵&nbsp;Tokyo&nbsp;(Shibuya) | Asia | large | left | 5062 | 3982 | plateau | 87 | 16873 | 41 (10) | 17 | 0.934 | 0 | 0 | 0 | 0 | ok |
| 🇹🇼&nbsp;Taipei&nbsp;(Main&nbsp;Station) | Asia | medium | right | 2923 | 2676 | overture | 48 | 17089 | 150 (0) | 26 | 0.783 | 0 | 0 | 0 | 0 | ok |
| 🇱🇦&nbsp;Luang&nbsp;Prabang | Asia | small | right | 1410 | 3593 | overture | 87 | 14398 | – | 7 | 0.99 | 0 | 0 | 0 | 0 | ok |
| 🇮🇳&nbsp;Mumbai&nbsp;(Fort) | Asia | large | left | 1856 | 1413 | overture | 42 | 11509 | 49 (27) | 47 | 0.838 | 0 | 0 | 0 | 0 | ok |
| 🇰🇿&nbsp;Almaty | Asia | medium | right | 531 | 524 | overture | 86 | 22129 | 17 (0) | 6 | 0.992 | 0 | 0 | 0 | 0 | ok |
| 🇬🇧&nbsp;London&nbsp;(Westminster) | Europe | large | left | 2776 | 2059 | overture | 30 | 11725 | 46 (1) | 22 | 0.879 | 0 | 0 | 0 | 0 | ok |
| 🇫🇷&nbsp;Lyon&nbsp;(Bellecour) | Europe | medium | right | 2284 | 2518 | bdtopo | 135 | 18558 | 21 (20) | 24 | 0.916 | 0 | 0 | 0 | 0 | ok |
| 🇧🇪&nbsp;Leuven | Europe | small | right | 1550 | 5053 | overture | 26 | 20657 | 26 (15) | 5 | 0.956 | 1 | 4 | 14 | 0 | ok |
| 🇬🇷&nbsp;Athens&nbsp;(Syntagma) | Europe | large | right | 1702 | 3217 | overture | 164 | 19910 | 40 (0) | 23 | 0.921 | 0 | 0 | 0 | 0 | ok |
| 🇲🇹&nbsp;Valletta | Europe | small | left | 981 | 512 | overture | 68 | 8636 | 6 (0) | 8 | 0.988 | 0 | 0 | 0 | 0 | ok |
| 🇺🇸&nbsp;New&nbsp;York&nbsp;(Midtown) | North America | large | right | 2231 | 1405 | nyc | 14 | 8330 | 73 (60) | 22 | 0.701 | 0 | 0 | 0 | 0 | ok |
| 🇺🇸&nbsp;Portland,&nbsp;Oregon | North America | medium | right | 4370 | 711 | overture | 50 | 15785 | 27 (25) | 26 | 0.885 | 0 | 0 | 0 | 0 | ok |
| 🇺🇸&nbsp;Burlington,&nbsp;Vermont | North America | small | right | 2025 | 1983 | overture | 83 | 17281 | 10 (2) | 9 | 0.981 | 0 | 0 | 0 | 0 | ok |
| 🇲🇽&nbsp;Mexico&nbsp;City&nbsp;(Zócalo) | North America | large | right | 1135 | 2372 | overture | 31 | 7759 | 1 (0) | 25 | 0.971 | 0 | 0 | 0 | 0 | ok |
| 🇯🇲&nbsp;Kingston&nbsp;(Downtown) | North America | medium | left | 3629 | 4568 | overture | 36 | 11838 | – | 12 | 0.974 | 0 | 0 | 0 | 0 | ok |
| 🇧🇷&nbsp;São&nbsp;Paulo&nbsp;(Sé) | South America | large | right | 2158 | 3186 | overture | 85 | 18382 | 66 (58) | 11 | 0.851 | 0 | 0 | 0 | 0 | ok |
| 🇺🇾&nbsp;Montevideo | South America | medium | right | 1919 | 2393 | overture | 64 | 13693 | 3 (0) | 10 | 0.887 | 0 | 0 | 0 | 0 | ok |
| 🇦🇷&nbsp;Ushuaia | South America | small | right | 2256 | 2267 | overture | 129 | 13411 | 2 (0) | 13 | 0.962 | 0 | 0 | 0 | 0 | ok |
| 🇨🇴&nbsp;Bogotá&nbsp;(La&nbsp;Candelaria) | South America | large | right | 708 | 3442 | overture | 112 | 14097 | 47 (20) | 23 | 0.748 | 0 | 0 | 0 | 0 | ok |
| 🇬🇾&nbsp;Georgetown | South America | small | left | 3972 | 4384 | overture | 9 | 10449 | 7 (0) | 10 | 0.972 | 0 | 0 | 0 | 0 | ok |
| 🇦🇺&nbsp;Sydney&nbsp;(CBD) | Oceania | large | left | 2584 | 997 | overture | 111 | 15496 | 46 (45) | 19 | 0.935 | 0 | 0 | 0 | 0 | ok |
| 🇳🇿&nbsp;Auckland&nbsp;(CBD) | Oceania | medium | left | 3924 | 1139 | overture | 47 | 15420 | 54 (36) | 54 | 0.836 | 0 | 0 | 0 | 0 | ok |
| 🇳🇨&nbsp;Nouméa | Oceania | small | right | 1782 | 2465 | overture | 67 | 18542 | – | 12 | 0.992 | 0 | 0 | 0 | 0 | ok |
| 🇵🇬&nbsp;Port&nbsp;Moresby&nbsp;(Town) | Oceania | medium | left | 414 | 430 | overture | 158 | 13262 | 1 (0) | 14 | 0.992 | 0 | 0 | 0 | 0 | ok |
| 🇫🇯&nbsp;Suva | Oceania | small | left | 742 | 1431 | overture | 69 | 21237 | – | 3 | 0.993 | 0 | 0 | 0 | 0 | ok |
