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

The 20 maps added on 2026-12-28, tested the same day in the same way:

| Map | Continent | Size | Traffic | Lane links | Buildings | Building heights | Relief (m) | Scenery meshes | Bus lines (with timetable) | SUMO vehicles shown | Real-time factor | Left road | Stuck | Put back on lane | Collisions | Result |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 🇬🇭&nbsp;Accra&nbsp;(Makola) | Africa | medium | right | 1104 | 3477 | overture | 32 | 9054 | 46 (0) | 14 | 0.859 | 0 | 0 | 0 | 0 | ok |
| 🇪🇹&nbsp;Addis&nbsp;Ababa&nbsp;(Piassa) | Africa | large | right | 2276 | 4930 | overture | 103 | 19622 | 94 (53) | 17 | 0.873 | 0 | 0 | 0 | 0 | ok |
| 🇲🇦&nbsp;Casablanca&nbsp;(Centre) | Africa | large | right | 2947 | 1693 | overture | 40 | 7266 | 19 (0) | 7 | 0.822 | 0 | 0 | 0 | 0 | ok |
| 🇳🇦&nbsp;Windhoek | Africa | medium | left | 1765 | 1943 | overture | 72 | 17227 | 7 (0) | 43 | 0.707 | 0 | 0 | 0 | 0 | ok |
| 🇹🇿&nbsp;Dar&nbsp;es&nbsp;Salaam&nbsp;(Kariakoo) | Africa | large | left | 6831 | 3797 | overture | 20 | 11045 | 37 (0) | 15 | 0.779 | 0 | 0 | 0 | 0 | ok |
| 🇧🇩&nbsp;Dhaka&nbsp;(Motijheel) | Asia | large | left | 4352 | 2671 | overture | 31 | 9080 | 1 (0) | 17 | 0.805 | 0 | 0 | 0 | 0 | ok |
| 🇳🇵&nbsp;Kathmandu&nbsp;(Ratna&nbsp;Park) | Asia | medium | left | 1907 | 8079 | overture | 38 | 14671 | 9 (0) | 26 | 0.835 | 0 | 0 | 0 | 0 | ok |
| 🇦🇪&nbsp;Dubai&nbsp;(Deira) | Asia | large | right | 1662 | 842 | overture | 40 | 5147 | 6 (0) | 12 | 0.918 | 0 | 0 | 0 | 0 | ok |
| 🇸🇬&nbsp;Singapore&nbsp;(Downtown&nbsp;Core) | Asia | large | left | 2755 | 2113 | overture | 122 | 17115 | 76 (76) | 43 | 0.835 | 0 | 0 | 0 | 0 | ok |
| 🇻🇳&nbsp;Hanoi&nbsp;(Hoàn&nbsp;Kiếm) | Asia | large | right | 2989 | 9709 | overture | 31 | 24321 | 35 (0) | 23 | 0.666 | 0 | 0 | 0 | 0 | ok |
| 🇹🇭&nbsp;Bangkok&nbsp;(Silom) | Asia | large | left | 1840 | 3212 | overture | 50 | 12349 | 47 (5) | 2 | 0.899 | 0 | 0 | 0 | 0 | ok |
| 🇵🇱&nbsp;Warsaw&nbsp;(Śródmieście) | Europe | medium | right | 1972 | 1069 | overture | 18 | 14612 | 59 (53) | 8 | 0.791 | 0 | 0 | 0 | 0 | ok |
| 🇷🇴&nbsp;Bucharest&nbsp;(University&nbsp;Square) | Europe | medium | right | 2647 | 1878 | overture | 21 | 9807 | 25 (23) | 24 | 0.865 | 0 | 0 | 0 | 0 | ok |
| 🇪🇪&nbsp;Tallinn&nbsp;(Old&nbsp;Town) | Europe | medium | right | 1759 | 1560 | overture | 53 | 16213 | 85 (30) | 44 | 0.889 | 0 | 0 | 0 | 0 | ok |
| 🇧🇦&nbsp;Sarajevo | Europe | small | right | 1714 | 3010 | overture | 113 | 20532 | 11 (0) | 9 | 0.877 | 0 | 0 | 0 | 0 | ok |
| 🇵🇦&nbsp;Panama&nbsp;City&nbsp;(Bella&nbsp;Vista) | North America | medium | right | 1376 | 1681 | overture | 67 | 15834 | 5 (0) | 5 | 0.88 | 0 | 0 | 0 | 0 | ok |
| 🇨🇺&nbsp;Havana&nbsp;(Centro) | North America | medium | right | 4024 | 3415 | overture | 32 | 11487 | 30 (0) | 26 | 0.627 | 0 | 0 | 0 | 0 | ok |
| 🇵🇪&nbsp;Lima&nbsp;(Centre) | South America | large | right | 2400 | 2627 | overture | 42 | 8678 | 95 (0) | 36 | 0.872 | 0 | 0 | 0 | 0 | ok |
| 🇧🇴&nbsp;La&nbsp;Paz&nbsp;(San&nbsp;Francisco) | South America | medium | right | 2382 | 5447 | overture | 162 | 19207 | 64 (0) | 27 | 0.836 | 0 | 0 | 0 | 0 | ok |
| 🇼🇸&nbsp;Apia | Oceania | small | left | 1031 | 1131 | overture | 52 | 14372 | – | 14 | 0.876 | 1 | 0 | 0 | 0 | ok |

All 20 load and drive with their scenery, without collisions, stuck cars or hand edits. The autopilot left the road once, in Apia.
The real-time factor is 0.63-0.92 (median 0.85). It is not comparable with the table above: other jobs used the machine's processor and
graphics card, CARLA ran on the software Vulkan driver, and the busy cities' switches were not yet set (Havana, the slowest,
has them now).
