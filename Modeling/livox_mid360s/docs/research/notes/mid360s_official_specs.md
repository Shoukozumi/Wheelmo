# Livox Mid-360S: official specifications for a simulation digital twin

Research date: 2026-11-28. Labels used on every number:
- **[S]** = the source is explicitly about the **Mid-360S**.
- **[M360]** = the source is about the older **Mid-360** (shown only for comparison, never as a Mid-360S value).
- **[M360L]** = the source is about the newer, separate **Mid-360L** (a different product, shown only to prevent confusion).
- **[derived]** = my own measurement or calculation from an official Mid-360S file (STEP or PDF drawing). The method is given.

Primary sources (all fetched on 2026-11-28):
- [S-SPEC] Mid-360S Specs page, https://www.livoxtech.com/mid-360s/specs. The page shows no version. The site's embedded product metadata gives `"publish_time":"2026-04-09 20:00:00"`. [S]
- [S-PROD] Mid-360S product page, https://www.livoxtech.com/mid-360s [S]
- [S-FAQ] Mid-360S FAQ, https://www.livoxtech.com/mid-360s/faq. It has 31 Q&As. The answers sit in the page's embedded JSON, and I extracted them verbatim. [S]
- [S-DL] Mid-360S Downloads page, https://www.livoxtech.com/mid-360s/downloads [S]
- [S-UM] *Livox Mid-360S User Manual*. The cover says "v1.0 2026.04". The Downloads page lists it as 2026-06-01, and the PDF metadata gives creation as 2026-05-27. It has 30 pages. https://terra-1-g.djicdn.com/65c028cd298f4669a7f0e40e50ba1131/Mid-360S/UM/20260601/Livox_Mid-360s_User_Manual_en.pdf [S]
- [S-PI] *Livox Mid-360S Product Information* v1.0. The Downloads page lists it as 2026-04-15. The PDF was created 2025-08-14 and modified 2026-04-02, and it carries "Copyright © 2025". https://terra-1-g.djicdn.com/65c028cd298f4669a7f0e40e50ba1131/Mid-360S/PI/Livox_Mid-360s_Product_Information.pdf [S]
- [S-RN] *Livox Mid-360S Release Notes*, latest entry 2026.10.29. https://terra-1-g.djicdn.com/65c028cd298f4669a7f0e40e50ba1131/Mid-360S/RN/Livox_Mid-360S_Release_Notes_EN_V35.1.0113.pdf [S]
- [S-STEP] Mid-360S 3D Model (STEP). The Downloads page lists it as 2026-04-15. The STEP header reads `FILE_NAME('MID-360S_ASM','2025-06-12T12:25:12'...)` and shows a Creo Parametric export in mm. https://terra-1-g.djicdn.com/65c028cd298f4669a7f0e40e50ba1131/Mid-360S/Mid-360S%203D%20Model/mid-360S.stp [S]
- [S-FOVSTEP] Mid-360S FOV Model (STEP). The Downloads page lists it as 2026-04-15, and the STEP header is dated 2025-07-08. https://terra-1-g.djicdn.com/65c028cd298f4669a7f0e40e50ba1131/Mid-360S/Mid-360S%20FOV%E6%95%B0%E6%A8%A1/mid-360s_fov.stp [S]
- [WIKI-PROTO] Livox Wiki, "Mid-360 series" Ethernet communication protocol, v1.4.12 (20260921). It states: "This communication protocol is used for livox Mid 360 series LiDAR, including Mid 360, Mid 360S and Mid 360L." https://livox-wiki-en.readthedocs.io/en/latest/tutorials/new_product/mid360/livox_eth_protocol_mid360.html (source: `_sources/.../livox_eth_protocol_mid360.md.txt`) [S applies, shared document]
- [SDK2] Livox-SDK2 GitHub, HEAD c0796f0 (2026-09-21). Files used: `include/livox_lidar_def.h`, `include/livox_lidar_api.h`, `CHANGELOG.md`, `README.md`. https://github.com/Livox-SDK/Livox-SDK2 [S where the text names mid360s]
- [ROS2] livox_ros_driver2 GitHub, HEAD 2144554 (2026-09-21). Files used: `config/MID360s_config.json`, `CHANGELOG.md`, `README.md`, `src/comm/pub_handler.cpp`, `src/comm/comm.h`. https://github.com/Livox-SDK/livox_ros_driver2 [S where the text names Mid360s]
- Comparison sources: [M360-SPEC] https://www.livoxtech.com/mid-360/specs (site metadata publish_time 2023-01-09). [M360-UM] *Livox Mid-360 User Manual* v1.2 (2024.04), https://terra-1-g.djicdn.com/851d20f7b9f64838a34cd02351370894/Livox/Livox_Mid-360_User_Manual_EN.pdf. [M360-SIM] https://github.com/Livox-SDK/livox_laser_simulation (last commit 2023-03-29). [M360L-FAQ] The Livox Mid-360L FAQ entries `v3.support.mid360l.faq.*` are embedded in the livoxtech.com page data. I read them from the HTML of https://www.livoxtech.com/mid-360s. Their canonical page is presumably https://www.livoxtech.com/mid-360l/faq, but I did not fetch that URL directly.

---

## 1. Does the Mid-360S exist, which documents are current, and how is it distinguished from the Mid-360 and Mid-360L?

### Takeaway
Yes. The Mid-360S is a real, current Livox product with its own product, specs, FAQ and downloads pages, its own user manual, STEP models, firmware, and its own SDK device-type ID (35). Livox describes it as a cost-reduced redesign of the Mid-360 with the same performance class. A third product, the Mid-360L, appeared in September 2026 and must not be confused with either.

### Cited Findings
- Livox calls the product "Mid-360S, the latest generation of 3D LiDAR designed for intelligent mobile robots. Featuring advanced hybrid solid-state technology…" [S] — [S-PROD](https://www.livoxtech.com/mid-360s)
- The product-page metadata gives `"publish_time":"2026-04-09 20:00:00"` and an empty `"buylink":""`. [S] — [S-SPEC embedded data](https://www.livoxtech.com/mid-360s/specs)
- SDK device-type enum: `kLivoxLidarTypeMid360 = 9`, `kLivoxLidarTypeMid360s = 35`, `kLivoxLidarTypeMid360l = 41`. [S] — [SDK2 livox_lidar_def.h](https://github.com/Livox-SDK/Livox-SDK2/blob/master/include/livox_lidar_def.h)
- The Downloads page lists these files, with the date shown next to each [S] — [S-DL](https://www.livoxtech.com/mid-360s/downloads):
  - User Manual (2026-06-01)
  - Product Information (2026-04-15)
  - Mid-360S 3D Model `.stp` (2026-04-15)
  - Mid-360S FOV Model `.stp` (2026-04-15)
  - 1-to-3 splitter cable 3D model `.stp` (2026-04-15)
  - Livox Viewer 2 v2.5.9 for Windows and Linux (2026-05-08)
  - Release Notes V35.1.0113 (2026-10-30)
  - Firmware `LIVOX_MID360S_FW_35.01.0113.bin` (2026-10-30)
- Firmware history from the release notes, with dates as written in the PDF [S] — [S-RN](https://terra-1-g.djicdn.com/65c028cd298f4669a7f0e40e50ba1131/Mid-360S/RN/Livox_Mid-360S_Release_Notes_EN_V35.1.0113.pdf):
  - 2026.04.15, "V35.1.0111": "Added configuration for motor low-speed mode. Added a switch to control point cloud transmission when time synchronization is interrupted. Added fault detection and reporting capabilities."
  - 2026.07.15, "V13.1.0112": "Added IMU range configuration options."
  - 2026.10.29, "V13.1.0113": "Fixed some known issues."
- SDK2 support history: commit "Support Mid-360s Lidar, set esc mode and pps sync mode" (2026-04-14). Release v1.3.1 (2026-04-15) adds "Support Mid-360S in README". Commit "Support Mid-360s Lidar set IMU range" (2026-07-24), recorded in CHANGELOG 1.5.2. [S] — [SDK2](https://github.com/Livox-SDK/Livox-SDK2)
- ROS driver support: commit "support Mid-360s Lidar, Ubuntu 24.04 and ROS2 Jazzy" (2026-04-14, tag 1.2.6). CHANGELOG [1.2.5]: "Support Mid-360s Lidar." [S] — [ROS2](https://github.com/Livox-SDK/livox_ros_driver2)
- The Mid-360L is a different product. It has a different origin height (48.83 mm vs 47 mm), a different IMU position, 12–27 V supply and 4.2 W power. Livox: "Compared with Mid-360S, Mid-360L optimizes the low-temperature startup heating logic and only supports the Cartesian coordinate system data format." [M360L] — [M360L-FAQ, embedded in livoxtech.com page data](https://www.livoxtech.com/mid-360s)

### Inferences
- The Mid-360S was publicly launched around 9–15 April 2026. The evidence is the page publish time, the first firmware on 2026-04-15, and SDK and driver support added on 2026-04-14 and 2026-04-15. Design files are older: the STEP was exported in June 2025 and the Product Information PDF was created in August 2025.
- Search results and resellers often mix "Mid-360", "Mid-360S" and now "Mid-360L". Check device-type ID 35 and the "Mid360s" config key to confirm which unit you are dealing with.

### Gaps
- I found no official press release for the Mid-360S in the Livox newsroom page data (https://www.livoxtech.com/news). Only a navigation link to /mid-360s appears there.
- The release notes are inconsistent. The firmware is labelled "V13.1.011x" in two entries but "V35.1.0111" in the first, and the file names use "35.01.011x". Treat the file name (35.01.0113) as the identifier.

---

## 2. Optics and scanning (wavelength, laser class, FOV, resolution, channels, scan type, frame rate, point rate, returns)

### Takeaway
Mid-360S: 905 nm, Class 1 eye-safe, 360° horizontal × 59° vertical field of view (−7° to +52°, "typical value"), non-repetitive scanning only, 200,000 points/s (first return), 10 Hz typical frame rate, single echo. The number of laser channels is not published.

### Cited Findings
- Laser wavelength: 905 nm. [S] — [S-SPEC](https://www.livoxtech.com/mid-360s/specs); [S-PI](https://terra-1-g.djicdn.com/65c028cd298f4669a7f0e40e50ba1131/Mid-360S/PI/Livox_Mid-360s_Product_Information.pdf)
- Laser safety: "Class 1 (IEC60825-1:2014) (Eye Safety)". The Product Information label adds "EN50689:2021/EN60825-1:2014+A11:2021/IEC60825-1:2014. Complies with 21 CFR 1040.10 and 1040.11 except for conformance with IEC 60825-1 Ed. 3., as described in Laser Notice No. 56, dated May 8, 2019" and "CLASS 1 CONSUMER LASER PRODUCT". [S] — [S-SPEC](https://www.livoxtech.com/mid-360s/specs); [S-PI](https://terra-1-g.djicdn.com/65c028cd298f4669a7f0e40e50ba1131/Mid-360S/PI/Livox_Mid-360s_Product_Information.pdf)
- Spec footnote 1: "The divergence of the embedded laser is 25.2° (horizontal) × 8° (vertical), which was measured at full width at half maximum. The maximum power of the embedded laser may exceed 70 W." [S] — [S-SPEC](https://www.livoxtech.com/mid-360s/specs)
- FOV: "Horizontal: 360°, Vertical: -7°~52° (typical value)". [S] — [S-SPEC](https://www.livoxtech.com/mid-360s/specs). The Mid-360 page gives the same angles without "(typical value)". [M360] — [M360-SPEC](https://www.livoxtech.com/mid-360/specs)
- User manual: "The FOV of the product is 360° horizontally and 59° at maximum vertically." The figure marks 52° above and 7° below horizontal. [S] — [S-UM §2.1](https://terra-1-g.djicdn.com/65c028cd298f4669a7f0e40e50ba1131/Mid-360S/UM/20260601/Livox_Mid-360s_User_Manual_en.pdf)
- Scan type: "Mid-360S only supports the non-repetitive scanning mode." [S] — [S-FAQ #2](https://www.livoxtech.com/mid-360s/faq). In the protocol, `pattern_mode` 0x00 is non-repetitive; repetitive (0x01) and low-frame-rate repetitive (0x02) are "Not Support Now". [S applies] — [WIKI-PROTO key 0x0001](https://livox-wiki-en.readthedocs.io/en/latest/tutorials/new_product/mid360/livox_eth_protocol_mid360.html)
- The product page describes the mechanism as "Livox's unique rotating mirror hybrid-solid technology". [S] — [S-PROD](https://www.livoxtech.com/mid-360s)
- Point rate: "200,000 points/s (first return)". Frame rate: "10 Hz (typical value)". [S] — [S-SPEC](https://www.livoxtech.com/mid-360s/specs)
- Returns: the protocol defines only single-echo point data types (1: Cartesian 32-bit, 2: Cartesian 16-bit, 3: spherical), each with 96 points per UDP packet. No dual-echo type is listed for the Mid-360 series. [S applies] — [WIKI-PROTO §Data Types](https://livox-wiki-en.readthedocs.io/en/latest/tutorials/new_product/mid360/livox_eth_protocol_mid360.html)
- The protocol's `frame_cnt` field says: "For non-repeating scans, this field is invalid." Each packet carries a timestamp for its first point, and the N points are "equally spaced" across `time_interval`, which is given in units of 0.1 µs. [S applies] — [WIKI-PROTO](https://livox-wiki-en.readthedocs.io/en/latest/tutorials/new_product/mid360/livox_eth_protocol_mid360.html)
- Angular resolution: "Mid-360S uses non-repetitive scanning. The average angular resolution of a single frame (100 ms) is about 1.3°×1.3°. … integrating 5 frames (500 ms) achieves an average angular resolution of 0.5°, and the highest resolution can reach 0.1°." [S] — [S-FAQ #14](https://www.livoxtech.com/mid-360s/faq)
- Coverage: "when the integration time is 0.1 seconds, the FOV coverage of the product is similar to a 32-line mechanical LiDAR sensor. As the integration time increases to 0.5 seconds, the FOV coverage … approaches 70%, which is higher than that of a 64-line mechanical LiDAR." The manual also plots average angular gap against integration time from 0 to 1.6 s. [S] — [S-UM §2.2](https://terra-1-g.djicdn.com/65c028cd298f4669a7f0e40e50ba1131/Mid-360S/UM/20260601/Livox_Mid-360s_User_Manual_en.pdf)
- Motor speed: protocol key 0x0021 `speed_mode` is "0: Motor normal mode, 1: Motor low-speed mode(360S), 2: Motor high-speed mode(360L)". The SDK comment reads `kLivoxEscSpeedSlow = 0x01, // mid360s / mid360l`. `SetLivoxLidarEscMode` is noted as "mid360 and hap lidar does not support this function." [S] — [WIKI-PROTO](https://livox-wiki-en.readthedocs.io/en/latest/tutorials/new_product/mid360/livox_eth_protocol_mid360.html); [SDK2 livox_lidar_def.h / livox_lidar_api.h](https://github.com/Livox-SDK/Livox-SDK2)
- Point-frequency mode (key 0x0029: 80k/50k/100k) is marked "(360L)" only, i.e. not for the Mid-360S. [M360L] — [WIKI-PROTO](https://livox-wiki-en.readthedocs.io/en/latest/tutorials/new_product/mid360/livox_eth_protocol_mid360.html); [SDK2 api.h "only mid360l support this function"](https://github.com/Livox-SDK/Livox-SDK2)
- FOV can be restricted. The user can configure up to two angular regions (keys 0x0015/0x0016/0x0017), and "the lidar only samples in this area". [S] — [S-UM §3.5](https://terra-1-g.djicdn.com/65c028cd298f4669a7f0e40e50ba1131/Mid-360S/UM/20260601/Livox_Mid-360s_User_Manual_en.pdf); [WIKI-PROTO](https://livox-wiki-en.readthedocs.io/en/latest/tutorials/new_product/mid360/livox_eth_protocol_mid360.html)
- Detection mode Normal/Sensitive: "Sensitive … enhanced [detection of] low-reflectivity objects … the noise rate may increase slightly". [S] — [S-UM §3.5 footnote 1](https://terra-1-g.djicdn.com/65c028cd298f4669a7f0e40e50ba1131/Mid-360S/UM/20260601/Livox_Mid-360s_User_Manual_en.pdf)
- ROS driver: Mid-360S packets are handled identically to Mid-360 (`dev_type==kLivoxLidarTypeMid360||dev_type==kLivoxLidarTypeMid360s → packet.line_num = kLineNumberMid360`), and `const uint8_t kLineNumberMid360 = 4;`. [S] — [ROS2 src/comm/pub_handler.cpp L135, comm.h L82](https://github.com/Livox-SDK/livox_ros_driver2)
- The official Mid-360S STEP contains a sub-assembly named `000_MINICF-P0_ASM_4LINE_ASM_19_ASM`. [S] — [S-STEP](https://terra-1-g.djicdn.com/65c028cd298f4669a7f0e40e50ba1131/Mid-360S/Mid-360S%203D%20Model/mid-360S.stp)
- Official scan pattern for simulation exists for the **Mid-360 only**: `scan_mode/mid360.csv` has 800,000 rows with columns "Time/s, Azimuth/deg, Zenith/deg". The "Time" column is really an index from 1 to 800000. Azimuth spans 0–360° and zenith 37.836°–97.212°, which is elevation +52.16° to −7.21°. The companion `urdf/livox_mid360.xacro` uses `samples=24000`, `laser_min_range=0.1`, `laser_max_range=200.0`, default noise stddev 0.01 and update_rate 10. These are simulation parameters, not specs. [M360] — [M360-SIM](https://github.com/Livox-SDK/livox_laser_simulation)

### Inferences
- The "4 lines" value appears in the driver and in a CAD sub-assembly name, which suggests a 4-channel transceiver. Livox does not publish it as a spec, so treat "4 channels" as unofficial.
- The Mid-360 scan-pattern CSV fits the Mid-360S FOV exactly (−7.21° to +52.16°). Livox says only non-critical parts changed (Section 8). It is therefore a reasonable, but unofficial, proxy for the Mid-360S scan pattern in Isaac Lab. At 200 kpts/s the 800k rows equal 4 s of scanning, or 20,000 points per 10 Hz frame.
- At 96 points per packet and 200 kpts/s, the sensor sends about 2,083 point packets/s, so the per-point time spacing is about 5 µs.

### Gaps
- Livox publishes no official horizontal or vertical angular *resolution* per point, no beam divergence of the emitted measurement beam (the 25.2°×8° figure is the bare emitter), and no channel count for the Mid-360S.
- Livox does not document how "motor low-speed mode" changes frame rate, point rate or the scan pattern.
- No official Mid-360S scan-pattern file (CSV) or official simulation model exists in the Livox GitHub organization as of 2026-11-28.

---

## 3. Range performance (10% / 80% range, blind zone, precision, accuracy, angular precision)

### Takeaway
Mid-360S: 40 m at 10% reflectivity (typical, 100 klx), 100 m cut-off, 0.1 m blind zone, range precision ≤2 cm (1σ) at 10 m and ≤4 cm at 0.2 m, angular precision <0.15° (1σ). Livox publishes **no 80%-reflectivity range** and no absolute-accuracy figure for the Mid-360S.

### Cited Findings
- "Detection Range (@ 100 klx): 40 m@10% reflectivity (typical value) / 100 m (cut-off range)". [S] — [S-SPEC](https://www.livoxtech.com/mid-360s/specs)
- Product page footnote 3: "Mid-360S has a maximum detection range of 100 m (cut-off range). At an ambient temperature of 25°C, the typical maximum detection distance is 40 m when the target object has a surface reflectivity of 10%." [S] — [S-PROD](https://www.livoxtech.com/mid-360s)
- Range depends on elevation: "the closer to the upper edge, the shorter the effective detection range is; the closer to the lower edge, the longer… when an object with a reflectivity of 10% is placed near the lowest border of the vertical FOV, the object can be detected as far as 40 m." The polar figure in the manual has 0°/15°/30°/45°/60° rays and 10–40 m rings. [S] — [S-UM §2.1](https://terra-1-g.djicdn.com/65c028cd298f4669a7f0e40e50ba1131/Mid-360S/UM/20260601/Livox_Mid-360s_User_Manual_en.pdf)
- If a point has no return or is beyond range ("such as further than 100 m"), it is output as (0,0,0) in Cartesian coordinates, or (0, θ, φ) in spherical. [S] — [S-UM §3.5](https://terra-1-g.djicdn.com/65c028cd298f4669a7f0e40e50ba1131/Mid-360S/UM/20260601/Livox_Mid-360s_User_Manual_en.pdf)
- Blind zone: "Close Proximity Blind Zone: 0.1 m". Footnote 2: "Target objects within 0.1 to 0.2 m from Mid-360S can be detected and point cloud data can be recorded. However, since the detection precision cannot be guaranteed, the data should be taken as a reference only." [S] — [S-SPEC](https://www.livoxtech.com/mid-360s/specs)
- Range precision (1σ): "≤2 cm (@10 m), ≤4 cm (@0.2 m)", tested at 25 °C with an 80%-reflectivity target. Footnote 5 adds: "For target objects within 0.1 to 1 m away from Mid-360S, if they have a low reflectivity or are thin and tiny, the detection effect cannot be guaranteed… black foam and the surface of water or objects that have been polished, have a matte finish, thin lines, etc." Footnote 3: with targets of different reflectivity, "the accuracy of point cloud data at certain positions might decrease slightly." [S] — [S-SPEC](https://www.livoxtech.com/mid-360s/specs)
- Angular precision (1σ): "<0.15º". [S] — [S-SPEC](https://www.livoxtech.com/mid-360s/specs)
- Reflectivity output: 0–255. "0 to 150 corresponds to the reflectivity within the range of 0 to 100% in the Lambertian reflection model. 151 to 255 corresponds to … retroflection properties. When the target is less than 2 m from the product, it may result in a large reflectivity error." [S] — [S-UM §3.5](https://terra-1-g.djicdn.com/65c028cd298f4669a7f0e40e50ba1131/Mid-360S/UM/20260601/Livox_Mid-360s_User_Manual_en.pdf)
- Comparison: the Mid-360 lists "40 m @ 10% reflectivity, 70 m @ 80% reflectivity", "≤2 cm (@10 m), ≤3 cm (@0.2 m)", and the same 0.1 m blind zone and <0.15°. [M360] — [M360-SPEC](https://www.livoxtech.com/mid-360/specs)
- A reseller (Amazon) states "≥38 m @10% / 100 m max @80%". This conflicts with the official sheet and is not used. [secondary, unreliable] — [Amazon listing](https://www.amazon.com/Livox-Mid-360S-LiDAR-Sensor-Built/dp/B0H86N49R4)

### Inferences
- For a simulation noise model, a Gaussian range noise of σ ≈ 0.02 m at 10 m, rising to about 0.04 m at 0.2 m, matches the 1σ precision figures. The angular jitter is σ < 0.15°. Use a 0.1 m minimum range, and optionally mark returns from 0.1 to 0.2 m as unreliable. The 100 m cut-off is the maximum output distance. A realistic 10%-reflectivity limit is about 40 m near the bottom of the FOV and shorter toward +52°.
- The S sheet replaces the Mid-360's "70 m @ 80%" line with "100 m (cut-off range)". This is a change of presentation and does not establish that the 80% range improved.

### Gaps
- No official Mid-360S 80%-reflectivity range, no absolute range accuracy (bias), and no numeric range-versus-elevation curve beyond the qualitative polar figure.

---

## 4. Robustness (false alarm rate, anti-interference, sunlight, temperature, IP, vibration, reliability)

### Takeaway
Mid-360S: false alarm rate <0.01% at 100 klx, active anti-interference, works in direct sunlight, −20 to 55 °C operating, IP67, shock <30 g and vibration <3 g, MTTF 12,000 h.

### Cited Findings
- "False Alarm Rate (@ 100 klx): <0.01%". Footnote 6: "The false alarm ratio of the noise created by the stray light in a test environment of 100 klx at a temperature of 25° C." [S] — [S-SPEC](https://www.livoxtech.com/mid-360s/specs)
- "Anti-Interference Function: Available". FAQ #6: "The active anti-interference function of Mid-360S provides reliable performance without disruption from multiple LiDAR signals, even transmitting at the same frequency band in close proximity." [S] — [S-SPEC](https://www.livoxtech.com/mid-360s/specs); [S-FAQ](https://www.livoxtech.com/mid-360s/faq)
- Sunlight, FAQ #9: "Yes. Mid-360S is unaffected by bright-light environments, while maintaining noise at a low level." The range spec is stated at 100 klx. [S] — [S-FAQ](https://www.livoxtech.com/mid-360s/faq)
- Operating temperature: −20 °C to 55 °C. Storage: −40 °C to 70 °C. IP67. [S] — [S-SPEC](https://www.livoxtech.com/mid-360s/specs); [S-PI](https://terra-1-g.djicdn.com/65c028cd298f4669a7f0e40e50ba1131/Mid-360S/PI/Livox_Mid-360s_Product_Information.pdf); [S-UM §4.1](https://terra-1-g.djicdn.com/65c028cd298f4669a7f0e40e50ba1131/Mid-360S/UM/20260601/Livox_Mid-360s_User_Manual_en.pdf)
- Thermal: the shell should be kept "not exceed 80° C". A high-temperature warning is issued, and the unit "will stop operating automatically if the temperature is too high". [S] — [S-SPEC footnote 7](https://www.livoxtech.com/mid-360s/specs)
- Vibration: "Mechanical shock: < 30 g; Vibration: < 3 g". MTTF: "12,000 hours under ambient temperature". EMC: "EN 55032:2015 and EN 61326:2013". [S] — [S-FAQ #28, #21, #22](https://www.livoxtech.com/mid-360s/faq)
- Weather: "there may be noise from rain, fog, or dust … the noise can be filtered using the Tag values". The tag byte uses bits 0–1 for "dragging/glue" noise between objects, bits 2–3 for rain, fog and dust, and bits 4–5 for other. Each field takes 0 (high confidence), 1 (moderate) or 2 (low). [S] — [S-FAQ #20](https://www.livoxtech.com/mid-360s/faq); [S-UM §3.5](https://terra-1-g.djicdn.com/65c028cd298f4669a7f0e40e50ba1131/Mid-360S/UM/20260601/Livox_Mid-360s_User_Manual_en.pdf)
- FAQ #8 advises against a hood: "an additional hood can change the optical path or cause signal loss… which may affect the nearby point clouds." The manual says the FOV must not be blocked by any object, "including glass". It also warns about overlapping LiDAR FOVs: "If the laser beams are pointed right at each other, irreversible damage may be caused." [S] — [S-FAQ](https://www.livoxtech.com/mid-360s/faq); [S-UM §2.1, §3.1](https://terra-1-g.djicdn.com/65c028cd298f4669a7f0e40e50ba1131/Mid-360S/UM/20260601/Livox_Mid-360s_User_Manual_en.pdf)
- Acoustic noise: FAQ #15 says "does not exceed 45 dB" within 40 cm, while FAQ #25 says "less than 57.2 dBA" at 20 cm in a ≤33 dBA chamber. The two answers are inconsistent. [S] — [S-FAQ](https://www.livoxtech.com/mid-360s/faq)

### Inferences
- For a wheelchair mount, a sensor angled so that another LiDAR's emitter shines straight into it should be avoided. This matters if two Mid-360S units are mounted facing each other.

### Gaps
- No numeric rain or fog attenuation model, and no anti-interference test conditions, are published.

---

## 5. Built-in IMU (chip, rate, ranges, location)

### Takeaway
Mid-360S IMU: TDK ICM40609 (6-axis). It defaults to 200 Hz, ±4 g and ±2000 °/s, and since firmware 0112 (July 2026) it can be set to 50/100/200/500 Hz, ±4 to 32 g and ±15.625 to 2000 dps. Its axes are aligned with the point-cloud frame, and it sits at x=11.0, y=23.29, z=−44.12 mm from the point-cloud origin.

### Cited Findings
- "IMU: Built-in IMU Model: ICM40609". [S] — [S-SPEC](https://www.livoxtech.com/mid-360s/specs)
- FAQ #3: "The measurement range of the accelerometer and gyroscope is ±4 g and ±2000 deg/s respectively… When enabled, Mid-360S outputs IMU data at a frequency of 200 Hz." [S] — [S-FAQ](https://www.livoxtech.com/mid-360s/faq)
- Manual: "IMU chip (with a 3-axis accelerometer and a 3-axis gyroscope) … push IMU data at a frequency of 200 Hz after power-on … directions … same with that of the point cloud coordinates. The position of the IMU chip in the point cloud coordinates is x=11.0 mm, y=23.29 mm, z=-44.12 mm." [S] — [S-UM §3.5 "IMU Data"](https://terra-1-g.djicdn.com/65c028cd298f4669a7f0e40e50ba1131/Mid-360S/UM/20260601/Livox_Mid-360s_User_Manual_en.pdf)
- The Mid-360 manual gives the identical sentence and position (x=11.0, y=23.29, z=−44.12 mm). [M360] — [M360-UM](https://terra-1-g.djicdn.com/851d20f7b9f64838a34cd02351370894/Livox/Livox_Mid-360_User_Manual_EN.pdf)
- For contrast, the Mid-360L IMU sits at (23.68, −22.05, −43.86) mm. [M360L] — [M360L-FAQ a10](https://www.livoxtech.com/mid-360s)
- Configurable IMU (key 0x002B `imu_sensor_cfg`): "output_rate 0:200Hz, 1:500Hz, 2:100Hz, 3:50Hz; accel_range 0:±4g, 1:±8g, 2:±16g, 3:±32g; gyro_range 0:±2000 … 7:±15.625 dps". The SDK notes "only mid360l / mid360s support this function". Release notes V…0112 (2026.07.15): "Added IMU range configuration options." [S] — [WIKI-PROTO](https://livox-wiki-en.readthedocs.io/en/latest/tutorials/new_product/mid360/livox_eth_protocol_mid360.html); [SDK2 api.h `SetLivoxLidarImuRange`](https://github.com/Livox-SDK/Livox-SDK2); [S-RN](https://terra-1-g.djicdn.com/65c028cd298f4669a7f0e40e50ba1131/Mid-360S/RN/Livox_Mid-360S_Release_Notes_EN_V35.1.0113.pdf)
- IMU packet fields: gyro_x/y/z as floats in rad/s, then acc_x/y/z as floats in **g** (not m/s²). The default UDP port is 56400 on the LiDAR and 56401 on the host. [S applies] — [WIKI-PROTO Data Type 0](https://livox-wiki-en.readthedocs.io/en/latest/tutorials/new_product/mid360/livox_eth_protocol_mid360.html); [ROS2 config/MID360s_config.json](https://github.com/Livox-SDK/livox_ros_driver2/blob/master/config/MID360s_config.json)

### Inferences
- z = −44.12 mm puts the IMU about 2.9 mm above the mounting face, since the origin is 47.0 mm above the base (Section 6). The Mid-360S values are byte-identical to the Mid-360's, so Livox probably carried them over unchanged. That is consistent with "non-critical" changes only, but the S documentation does not say so explicitly.

### Gaps
- No official IMU noise density, bias stability or axis-misalignment figures for the Mid-360S. These would have to come from the TDK ICM-40609 datasheet, which is not a Livox source.

---

## 6. Physical geometry (dimensions, mass, origin, mounting holes, connector, STEP-derived frame)

### Takeaway
Mid-360S: 65 × 65 × 60 mm, 265 g. The point-cloud origin O sits on the body's vertical centreline, **47.0 mm above the bottom mounting face**. The underside has 4× M3 holes 5 mm deep on a 48 × 36 mm pattern, plus a Ø3.0 locating hole and a 3.0 mm locating slot. An M12 A-coded 12-pin male connector protrudes 6 mm from the −X side, with its axis 17.3 mm above the base. The official STEP uses a different origin and axis convention from the sensor frame. The transform is given below.

### Cited Findings
- "Dimensions: 65×65×60 mm"; "Weight: 265 g". [S] — [S-SPEC](https://www.livoxtech.com/mid-360s/specs)
- Manual drawing ("Unit: mm") [S] — [S-UM §3.1 "Dimensions", p.16](https://terra-1-g.djicdn.com/65c028cd298f4669a7f0e40e50ba1131/Mid-360S/UM/20260601/Livox_Mid-360s_User_Manual_en.pdf):
  - body 65.0±0.5 × 65.0±0.5
  - total width including connector 71.0
  - height 60.0±0.8
  - origin **O at 47.0** above the base
  - 39.5 from the base to the top of the base or locking-ring section
  - connector axis 17.3 above the base
  - "4-M3 ↧5" holes at 48.0 × 36.0 spacing
  - locating features "Ø3.0 +0.1/0 ↧1.8" and a "3.0 +0.1/0 ↧1.8" slot, 39.0 apart, with the round hole 16.0 from the centre line
  - text: "The bottom surface of the product has four M3 mounting holes with a depth of 5 mm."
- Origin definition: "The origin of Mid-360S is 47mm away from the base." This appears in Livox's Mid-360L FAQ, which says the Mid-360L origin changed from 47 mm to 48.83 mm. The Mid-360L origin is defined as follows: "Taking the base as the central normal line, and the cross-section at a 0° angle of the dome's horizontal light emission direction, the intersection with the normal line is the coordinate origin." [S value stated in a M360L document] — [M360L-FAQ a5/a6](https://www.livoxtech.com/mid-360s)
- Axes (manual §3.4 figure): O-XYZ is right-handed with Z up. In the top view, +X points away from the M12 connector, so the connector is on the −X side, and +Y points 90° clockwise from +X when viewed from above. [S] — [S-UM §3.4, p.19](https://terra-1-g.djicdn.com/65c028cd298f4669a7f0e40e50ba1131/Mid-360S/UM/20260601/Livox_Mid-360s_User_Manual_en.pdf)
- Spherical convention: "X = r×sin(θ)×cos(φ), Y = r×sin(θ)×sin(φ), Z = r×cos(θ)", where θ is the zenith angle from +Z. The protocol encodes theta as zenith [0, 18000] and phi as azimuth [0, 36000], both in 0.01°. [S] — [S-UM §3.5](https://terra-1-g.djicdn.com/65c028cd298f4669a7f0e40e50ba1131/Mid-360S/UM/20260601/Livox_Mid-360s_User_Manual_en.pdf); [WIKI-PROTO](https://livox-wiki-en.readthedocs.io/en/latest/tutorials/new_product/mid360/livox_eth_protocol_mid360.html)
- Mounting rules [S] — [S-UM §3.1](https://terra-1-g.djicdn.com/65c028cd298f4669a7f0e40e50ba1131/Mid-360S/UM/20260601/Livox_Mid-360s_User_Manual_en.pdf):
  - "There is no orientation requirement… Use the bottom surface for mounting. If mounting the product upside down, allow a space of no less than 0.5 m between the mounting surface and the ground."
  - "cannot bear any extra payload"
  - "at least 10 mm around the device"
  - metal base plate "thickness of no less than 3 mm, and an area of no less than 10000 mm² … exposed to the air"
- Connector: "M12 A-Code aviation connector (male). The M12 12P A-code fully shielded male connector meets the IEC 61076-2-101 standard. The recommended female connector type is Finecables, part number MA12FAHD12STXXXB14. Both connectors have an IP rating of IP67." Cable "bending radius must be at least 60 mm". Lock-nut torque "1.5 to 2.0 N·m". [S] — [S-UM §1.2, §3.3](https://terra-1-g.djicdn.com/65c028cd298f4669a7f0e40e50ba1131/Mid-360S/UM/20260601/Livox_Mid-360s_User_Manual_en.pdf)
- Mid-360 comparison drawing: total width including connector **73.0**, height **60.0±0.5**, connector axis **14.3** above the base. The 47.0 origin, 39.5, 48.0/36.0, 39.0/16.0 and 4-M3 depth-5 features are the same. [M360] — [M360-UM v1.2 "Dimensions"](https://terra-1-g.djicdn.com/851d20f7b9f64838a34cd02351370894/Livox/Livox_Mid-360_User_Manual_EN.pdf)
- **STEP-derived geometry [derived from S-STEP]**:
  - Method: I parsed the STEP assembly with my own script, composed all 18 `ITEM_DEFINED_TRANSFORMATION`s, and took bounding boxes of the B-rep vertices. I also read off cylinder and sphere centres and radii.
  - Units: mm. Parts: `MID-360S_ASM`, `OUT_SHELL` (housing, surface model), 4× `YC_ST_LL000301` (corner screws), 4× `YC_ST_LL000870` (connector-flange screws) and `WIRE_1`. No internal optics are modelled.
  - STEP frame: **+Y is up**. The body is centred on X = Z = 0. Bottom (mounting) face at Y = −25.92, flat top of the dome at Y = +34.08, so the height is 60.00. Body X and Z range ±32.44, so the body is 64.88 wide. The connector sits on **+X** and reaches X = +38.30, protruding 5.86 mm.
  - M3 holes: Ø2.5 modelled bore (r = 1.25) with a Ø2.9 chamfer at the face, from Y = −25.92 to −20.92, so **5.0 mm deep**. Centres at **(X, Z) = (±24.0, ±18.0)**, which gives a 48 mm pitch along the connector axis and 36 mm across it.
  - Locating features: round hole Ø3.0 (r = 1.5), 1.8 mm deep, at **(X, Z) = (0, −16.0)**. Slot 3.0 mm wide, 1.8 mm deep, with arc centres at **(0, +22.0) and (0, +24.0)**, so its centre is at Z = +23.0 and it is 5 mm long along Z. Both lie on the line perpendicular to the connector axis.
  - Corner screws sit at (±29.2, ±27.5) in counterbores. They are not mounting holes.
  - Optical window: a spherical surface of **radius 22.0 mm** centred at Y = +13.383, which is 39.30 mm above the base. It is capped by a flat disc at Y = +34.08, about 7.5 mm in radius.
  - Connector-flange screws span Y = −14.82 to −2.51 at X = 24–29, so the connector axis is about 17.25 mm above the base. That matches the drawing's 17.3.
  - Origin O at 47.0 mm above the base corresponds to **STEP (0, +21.08, 0)**. **The STEP origin is therefore not the point-cloud origin.**
- **FOV STEP [derived from S-FOVSTEP]**:
  - `RECEIVE_FOV` is a solid of revolution about the vertical axis.
  - The upper boundary is a cone with half-angle 38° about +Y (elevation **+52.0°**), apex at Y = +20.479, which is 46.40 mm above the base.
  - The lower boundary is a cone with half-angle 83° about −Y (elevation **−7.0°**), apex at Y = +16.913, which is 42.83 mm above the base.
  - The solid is closed by a sphere of radius 929.08 mm centred at the lower apex.

### Inferences
- **STEP → sensor (point-cloud) frame transform**, in mm. This relies on the manual's figure placing the connector on −X, the STEP placing it on +X, and both being right-handed:
  `x_s = −X_step`, `y_s = +Z_step`, `z_s = Y_step − 21.08`.
  Equivalently, the sensor origin is at STEP (0, 21.08, 0), and the rotation matrix is R = [[−1,0,0],[0,0,1],[0,1,0]] (det = +1).
- In the sensor frame the bottom features are:
  - mounting face plane z_s = −47.0 mm
  - M3 holes at (x_s, y_s) = (±24.0, ±18.0)
  - round locating pin hole at (0, −16.0)
  - locating slot centred at (0, +23.0), long axis along y_s
  - connector exiting toward −x_s, axis at z_s ≈ −29.7 mm (17.3 − 47.0), tip at x_s ≈ −38.3 mm
  - dome sphere centre at z_s ≈ −7.7 mm, top cap at z_s = +13.0 mm
  - IMU at (11.0, 23.29, −44.12)

  Verify the sign of y_s against the physical unit, or the STEP opened in CAD, before machining a bracket. The manual's bottom-view drawing does not state whether it is viewed from above or below.
- The FOV boundary cones in the FOV STEP do not share one apex with O. The +52° boundary starts about 0.6 mm below O, and the −7° boundary about 4.2 mm below O. For ray-casting, placing all rays at O (47.0 mm above the base) with −7° to +52° is an approximation good to a few mm. For a self-occlusion study on a wheelchair, the FOV STEP gives the exact keep-out volume to check against the frame.

### Gaps
- No separate 2D mechanical-drawing PDF is published for the Mid-360S. The only official 2D dimensions are those in the user manual (p.16).
- No official statement exists of hole-pattern positions relative to O in sensor-frame coordinates. Those above are derived.
- The mass distribution, centre of mass and inertia are not published (only the total of 265 g). The STEP is a surface model, so it cannot yield a reliable centre of mass.

---

## 7. Electrical, network, time sync, data protocol and software

### Takeaway
Mid-360S: 9–27 V DC (12 V recommended), 6.5 W typical. Peaks are 18 W for about 8 s at startup and 14 W in self-heating below 0 °C. It uses 100BASE-TX Ethernet over UDP, PTPv2 (IEEE 1588-2008) or GPS PPS+GPRMC time sync, and the Livox SDK2 / livox_ros_driver2 stack with the "Mid360s" config key and device type 35. Points carry x, y, z, reflectivity, tag and timestamp (ns).

### Cited Findings
- Power: "6.5 W" (6.5 W at 25 °C ambient in the Product Information). "9 ~ 27 V DC". "recommended working voltage is 12 V. The minimum working voltage should be increased in a low-temperature environment." [S] — [S-SPEC](https://www.livoxtech.com/mid-360s/specs); [S-PI](https://terra-1-g.djicdn.com/65c028cd298f4669a7f0e40e50ba1131/Mid-360S/PI/Livox_Mid-360s_Product_Information.pdf); [S-UM §3.2](https://terra-1-g.djicdn.com/65c028cd298f4669a7f0e40e50ba1131/Mid-360S/UM/20260601/Livox_Mid-360s_User_Manual_en.pdf)
- Power peaks: "-20℃ to 0℃: … self-heating mode… can reach 14 W, which lasts at most 10 minutes. 0℃ to 35℃: The startup power is 18 W (which lasts for about 8 seconds). above 35℃: The startup power is 9 W (… about 8 seconds)." [S] — [S-UM §3.2](https://terra-1-g.djicdn.com/65c028cd298f4669a7f0e40e50ba1131/Mid-360S/UM/20260601/Livox_Mid-360s_User_Manual_en.pdf)
- M12 pinout (male and female) [S] — [S-UM §1.2](https://terra-1-g.djicdn.com/65c028cd298f4669a7f0e40e50ba1131/Mid-360S/UM/20260601/Livox_Mid-360s_User_Manual_en.pdf):

  | Pin | Signal | Wire colour |
  |---|---|---|
  | 1, 9 | Power+ (DC 9–27 V) | red |
  | 2, 3 | Ground | black |
  | 4 | Ethernet-TX+ | orange/white |
  | 5 | Ethernet-TX− | orange |
  | 6 | Ethernet-RX+ | green/white |
  | 7 | Ethernet-RX− | green |
  | 8 | LVTTL_IN 3.3 V, PPS | purple/white |
  | 10 | LVTTL_IN 3.3 V, GPS input | gray/white |
  | 11 | LVTTL_OUT 3.3 V, reserved | purple |
  | 12 | LVTTL_OUT 3.3 V, reserved | gray |

  The 1-to-3 splitter cable is 1.5 m long and "can only be used for testing and debugging". The manual warns: "DO NOT connect any PoE device".
- Network: "Data Port: 100 BASE-TX Ethernet" [S] — [S-SPEC](https://www.livoxtech.com/mid-360s/specs). Further details [S] — [S-UM §3.3](https://terra-1-g.djicdn.com/65c028cd298f4669a7f0e40e50ba1131/Mid-360S/UM/20260601/Livox_Mid-360s_User_Manual_en.pdf):
  - UDP transport with static IP.
  - Default IP "192.168.1.1XX (XX stands for the last two digits of the … serial number)", subnet mask 255.255.255.0, gateway 192.168.1.1.
  - "If more than three Livox Mid-360S are required, use a gigabit router or switch."
- Bandwidth: "The maximum data bandwidth is approximately 2.8 Mbps." [S] — [S-FAQ #17](https://www.livoxtech.com/mid-360s/faq)
- Time sync, spec row: "IEEE 1588-2008 (PTPv2), GPS". [S] — [S-SPEC](https://www.livoxtech.com/mid-360s/specs)
- Time sync, manual detail [S] — [S-UM §3.5 "Timestamp"](https://terra-1-g.djicdn.com/65c028cd298f4669a7f0e40e50ba1131/Mid-360S/UM/20260601/Livox_Mid-360s_User_Manual_en.pdf):
  - PTP: the sensor is a PTP "ordinary clock, only supports UDP/IPV4", with Sync/Follow_up/Delay_req/Delay_resp messages.
  - GPS: PPS with t0 = 1000 ms and high level t1 > 1 µs, plus GPRMC over serial at 9600 baud, 8 data bits, no parity. Alternatively the PPS timestamp can be sent over the network.
  - "Timestamps are displayed in format of 64-bit integers, and the unit is ns."
  - The paragraph mistakenly says "Mid-360".
- The Livox Wiki lists PTP, **gPTP** and GPS for the Mid-360. The shared protocol says "PTP time synchronization supports IEEE1588v2.0 UDP/IP synchronization, and gPTP L2 synchronization" and "does not support IEEE1588v2.1". [M360 page / shared S protocol] — [Livox Wiki Mid-360](https://livox-wiki-en.readthedocs.io/en/latest/tutorials/new_product/mid360/mid360.html); [WIKI-PROTO](https://livox-wiki-en.readthedocs.io/en/latest/tutorials/new_product/mid360/livox_eth_protocol_mid360.html)
- Protocol: Mid-360S uses the "Mid-360 series" protocol. Point packets have a 36-byte header (version, length, time_interval, dot_num, udp_cnt, frame_cnt, data_type, time_type, crc32, timestamp) and 96 points per packet. Data types [S applies] — [WIKI-PROTO](https://livox-wiki-en.readthedocs.io/en/latest/tutorials/new_product/mid360/livox_eth_protocol_mid360.html):
  - Type 1: int32 x, y, z in mm, then uint8 reflectivity and uint8 tag (14 B per point)
  - Type 2: int16 x, y, z in 10 mm units, then reflectivity and tag (8 B)
  - Type 3: uint32 depth in mm, uint16 theta and phi in 0.01°, then reflectivity and tag (10 B)
- Time types: 0 = no sync (time since power-on), 1 = PTP/gPTP, 2 = GPS. [S applies] — [WIKI-PROTO](https://livox-wiki-en.readthedocs.io/en/latest/tutorials/new_product/mid360/livox_eth_protocol_mid360.html)
- Drivers. FAQ #5 says the Mid-360S cannot use the SDK/ROS drivers of "previous Livox products"; it needs Livox SDK 2 and Livox ROS Driver 2. [S] — [S-FAQ](https://www.livoxtech.com/mid-360s/faq). The `config/MID360s_config.json` file [S] — [ROS2](https://github.com/Livox-SDK/livox_ros_driver2/blob/master/config/MID360s_config.json):
  - device key `"Mid360s"`, `"lidar_type": 8`
  - LiDAR ports cmd 56100, push 56200, point 56300, IMU 56400, log 56500
  - host ports 56101/56201/56301/56401/56501, host_ip 192.168.1.5
  - example LiDAR ip 192.168.1.12, `pcl_data_type: 1`, `pattern_mode: 0`, and an `extrinsic_parameter` block
  - launch files `rviz_MID360s.launch` / `msg_MID360s.launch` and their ROS 2 `_launch.py` equivalents
  - README: "The Mid360 and Mid360s LiDARs use the same port numbers and config structure, only with a different device key"
  - ROS 2 Jazzy and Ubuntu 24.04 are supported from 1.2.6.
- Livox Viewer 2 v2.5.9 for Windows and Linux is listed on the Mid-360S downloads page. Files are saved as `.lvx2`. [S] — [S-DL](https://www.livoxtech.com/mid-360s/downloads); [S-FAQ #7, #12](https://www.livoxtech.com/mid-360s/faq)
- Recommended open-source mapping: LIO-Livox. [S] — [S-FAQ #10](https://www.livoxtech.com/mid-360s/faq)

### Inferences
- The FAQ's "2.8 Mbps" is almost certainly **2.8 MB/s**: 200,000 pts/s × 14 B (Type 1) = 2.8 MB/s ≈ 22.4 Mbit/s before headers. That fits within 100BASE-TX and explains why more than three units need a gigabit switch.
- FAQ #5's "different communication protocol" refers to first-generation Livox SDK products (Avia, Mid-70 and others). The Mid-360S shares its protocol and driver code path with the Mid-360. An existing Mid-360 ROS pipeline should work with a config-key change.

### Gaps
- Livox S-specific documents do not state whether the Mid-360S supports gPTP. Only the shared protocol and the Mid-360 wiki page mention it.
- No per-point timestamp precision or PTP sync accuracy is published.

---

## 8. What changed from the Mid-360 to the Mid-360S (official change list, release date, price, marketing claims)

### Takeaway
Livox's official position is that the Mid-360S changes only non-critical materials and components (enclosure, locking ring, internal frame, wiring harness) to cut cost. Reliability and lifespan are unchanged, and it is a drop-in replacement. There is **no official claim** of a smaller blind zone, higher point rate or better near-field performance. The blind zone (0.1 m) and point rate (200k) are identical. No official price was found.

### Cited Findings
- FAQ #23: "Compared with Mid-360, Mid-360S has changes in non-critical materials or components such as the enclosure, locking ring, internal frame, and wiring harness to simplify the design, reduce cost, and improve product competitiveness. The reliability and lifespan of Mid-360S have been verified by Livox laboratories and remain consistent with Mid-360." FAQ #24: "Can Mid-360S seamlessly replace Mid-360? Yes." [S] — [S-FAQ](https://www.livoxtech.com/mid-360s/faq)
- Spec-sheet differences between [S-SPEC](https://www.livoxtech.com/mid-360s/specs) [S] and [M360-SPEC](https://www.livoxtech.com/mid-360/specs) [M360]:
  - The 80% line ("70 m @ 80%" on the Mid-360) is replaced by "100 m (cut-off range)".
  - Range precision at 0.2 m: ≤4 cm (S) vs ≤3 cm (Mid-360).
  - The FOV gains "(typical value)".
  - Power: "6.5 W" (S) vs "6.5 W (average)" (Mid-360).
  - Identical on both: 905 nm, Class 1, 0.1 m blind zone, 40 m @10%, ≤2 cm @10 m, <0.15°, 200,000 pts/s first return, 10 Hz, 100BASE-TX, PTPv2/GPS, <0.01% false alarm, ICM40609, −20–55 °C, IP67, 9–27 V, 65×65×60 mm, 265 g.
- Mechanical differences visible in the manuals: total width including connector 71.0 (S) vs 73.0 (Mid-360), connector axis height 17.3 vs 14.3, and height tolerance ±0.8 vs ±0.5. The origin is 47.0 mm in both. [S] — [S-UM p.16](https://terra-1-g.djicdn.com/65c028cd298f4669a7f0e40e50ba1131/Mid-360S/UM/20260601/Livox_Mid-360s_User_Manual_en.pdf); [M360] — [M360-UM p.11](https://terra-1-g.djicdn.com/851d20f7b9f64838a34cd02351370894/Livox/Livox_Mid-360_User_Manual_EN.pdf)
- Firmware and API features that are Mid-360S-specific (not Mid-360) according to the SDK: motor ESC speed mode ("mid360 and hap lidar does not support this function") and IMU range/rate configuration ("only mid360l / mid360s support this function"). [S] — [SDK2 livox_lidar_api.h](https://github.com/Livox-SDK/Livox-SDK2/blob/master/include/livox_lidar_api.h); [S-RN](https://terra-1-g.djicdn.com/65c028cd298f4669a7f0e40e50ba1131/Mid-360S/RN/Livox_Mid-360S_Release_Notes_EN_V35.1.0113.pdf)
- Warranty: "Due to product version differences, Mid-360S does not currently support global warranty." [S] — [S-FAQ #30](https://www.livoxtech.com/mid-360s/faq)
- Release timing: product page publish_time 2026-04-09 and first firmware 2026-04-15 (see Section 1). [S] — [S-SPEC embedded data](https://www.livoxtech.com/mid-360s/specs); [S-RN](https://terra-1-g.djicdn.com/65c028cd298f4669a7f0e40e50ba1131/Mid-360S/RN/Livox_Mid-360S_Release_Notes_EN_V35.1.0113.pdf)
- Price: the official product data has `"buylink":""`, and the DJI Store Mid-360S URL (https://store.dji.com/product/livox-mid-360s) redirected to a login wall (HTTP 406) during this session. A web search surfaced reseller prices only. One example is Funduinoshop at €772.95 incl. VAT with "available from 5 July 2026". This comes from a search snippet that I did not open, so it is secondary and unverified. [secondary] — [Funduinoshop](https://funduinoshop.com/en/robotics/livox-lidar/)

### Inferences
- For a digital twin, the Mid-360S can be modelled with the same optical and sensor behaviour as the Mid-360. The geometry should come from the Mid-360S STEP, because the connector differs from the Mid-360.

### Gaps
- No official MSRP for the Mid-360S, and no official press release or launch announcement, was found.

---

## 9. Official CAD / STEP / drawing downloads

### Takeaway
Yes. Livox publishes three official STEP files on the Mid-360S Downloads page: the sensor, its FOV volume, and the splitter cable. The only 2D dimensioned drawing is inside the user manual. No separate drawing PDF exists.

### Cited Findings
- Mid-360S 3D Model, listed 2026-04-15: https://terra-1-g.djicdn.com/65c028cd298f4669a7f0e40e50ba1131/Mid-360S/Mid-360S%203D%20Model/mid-360S.stp. The ASCII STEP (AP203 "CONFIG_CONTROL_DESIGN", mm, Creo) is about 5.0 MB and was exported 2025-06-12. [S] — [S-DL](https://www.livoxtech.com/mid-360s/downloads)
- Mid-360S FOV Model, listed 2026-04-15: https://terra-1-g.djicdn.com/65c028cd298f4669a7f0e40e50ba1131/Mid-360S/Mid-360S%20FOV%E6%95%B0%E6%A8%A1/mid-360s_fov.stp. It is the same sensor assembly plus a `RECEIVE_FOV` solid. [S] — [S-DL](https://www.livoxtech.com/mid-360s/downloads)
- Livox Aviation Connector 1-to-3 Splitter Cable 3D Model, listed 2026-04-15: https://terra-1-g.djicdn.com/65c028cd298f4669a7f0e40e50ba1131/Download/Livox%20%E8%88%AA%E6%8F%92%E4%B8%80%E5%88%86%E4%B8%89%E7%BA%BF.stp. It is the same URL as on the Mid-360 page, so it is shared between the two products. [S] — [S-DL](https://www.livoxtech.com/mid-360s/downloads)
- The 2D dimensioned drawing is on p.16 of the user manual, §3.1. [S] — [S-UM](https://terra-1-g.djicdn.com/65c028cd298f4669a7f0e40e50ba1131/Mid-360S/UM/20260601/Livox_Mid-360s_User_Manual_en.pdf)
- For comparison, the Mid-360 files are `mid-360-asm.stp` and `mid-360-fov-asm.stp` (2023-01-10) at https://terra-1-g.djicdn.com/65c028cd298f4669a7f0e40e50ba1131/Mid360/. Mid-360 sample point clouds (`Indoor_sampledata.lvx2`, `Outdoor_sampledata.lvx2`) are also offered. No Mid-360S sample data is listed. [M360] — [M360-SPEC downloads data](https://www.livoxtech.com/mid-360/specs)

### Inferences
- For Isaac Lab, convert `mid-360S.stp` to a mesh (OBJ/USD) and re-origin it to O at STEP (0, 21.08, 0), applying the axis remap from Section 6. Then attach the RTX/ray-cast LiDAR prim at that origin. `mid-360s_fov.stp` can serve as a visual FOV and occlusion check.

### Gaps
- No URDF/xacro, USD or Isaac Sim asset for the Mid-360S was found from Livox. The only official URDF is for the Mid-360 in the Gazebo-era `livox_laser_simulation` repo.

---

## 10. Consolidated digital-twin parameter sheet (Mid-360S)

### Takeaway
Every value below is an official Mid-360S value unless it is marked [derived] or [M360 proxy].

### Cited Findings
| Parameter | Value | Label / source |
|---|---|---|
| Wavelength / class | 905 nm / Class 1 (IEC 60825-1:2014) | [S] [S-SPEC](https://www.livoxtech.com/mid-360s/specs) |
| HFOV / VFOV | 360° / −7° to +52° (typical) | [S] [S-SPEC](https://www.livoxtech.com/mid-360s/specs) |
| Scan | non-repetitive only, rotating-mirror hybrid solid state | [S] [S-FAQ](https://www.livoxtech.com/mid-360s/faq), [S-PROD](https://www.livoxtech.com/mid-360s) |
| Point rate / frame rate | 200,000 pts/s (first return) / 10 Hz typical | [S] [S-SPEC](https://www.livoxtech.com/mid-360s/specs) |
| Returns | single echo (only single-echo data types defined) | [S applies] [WIKI-PROTO](https://livox-wiki-en.readthedocs.io/en/latest/tutorials/new_product/mid360/livox_eth_protocol_mid360.html) |
| Avg angular resolution | ≈1.3°×1.3° per 100 ms frame; 0.5° at 500 ms; best 0.1° | [S] [S-FAQ #14](https://www.livoxtech.com/mid-360s/faq) |
| Range | 40 m @10% (typical, 100 klx, lower FOV); 100 m cut-off | [S] [S-SPEC](https://www.livoxtech.com/mid-360s/specs) |
| 80% range | **not published for S** (Mid-360: 70 m) | [M360] [M360-SPEC](https://www.livoxtech.com/mid-360/specs) |
| Min range | 0.1 m (0.1–0.2 m reference only) | [S] [S-SPEC](https://www.livoxtech.com/mid-360s/specs) |
| Range precision 1σ | ≤2 cm @10 m; ≤4 cm @0.2 m | [S] [S-SPEC](https://www.livoxtech.com/mid-360s/specs) |
| Angular precision 1σ | <0.15° | [S] [S-SPEC](https://www.livoxtech.com/mid-360s/specs) |
| False alarm | <0.01% @100 klx | [S] [S-SPEC](https://www.livoxtech.com/mid-360s/specs) |
| IMU | ICM40609; 200 Hz, ±4 g, ±2000 dps default; configurable | [S] [S-FAQ](https://www.livoxtech.com/mid-360s/faq), [WIKI-PROTO](https://livox-wiki-en.readthedocs.io/en/latest/tutorials/new_product/mid360/livox_eth_protocol_mid360.html) |
| IMU position in LiDAR frame | (11.0, 23.29, −44.12) mm, axes aligned | [S] [S-UM](https://terra-1-g.djicdn.com/65c028cd298f4669a7f0e40e50ba1131/Mid-360S/UM/20260601/Livox_Mid-360s_User_Manual_en.pdf) |
| Size / mass | 65×65×60 mm / 265 g | [S] [S-SPEC](https://www.livoxtech.com/mid-360s/specs) |
| Origin height | 47.0 mm above base, on centreline | [S] [S-UM p.16](https://terra-1-g.djicdn.com/65c028cd298f4669a7f0e40e50ba1131/Mid-360S/UM/20260601/Livox_Mid-360s_User_Manual_en.pdf); [M360L-FAQ a6](https://www.livoxtech.com/mid-360s) |
| Mounting | 4× M3, 5 mm deep, 48×36 pattern; Ø3.0 locating hole + 3.0 mm slot, 1.8 mm deep | [S] [S-UM p.16](https://terra-1-g.djicdn.com/65c028cd298f4669a7f0e40e50ba1131/Mid-360S/UM/20260601/Livox_Mid-360s_User_Manual_en.pdf); positions [derived from S-STEP] |
| Connector | M12 A-coded 12-pin male, on −X, 6 mm protrusion, axis 17.3 mm above base | [S] [S-UM](https://terra-1-g.djicdn.com/65c028cd298f4669a7f0e40e50ba1131/Mid-360S/UM/20260601/Livox_Mid-360s_User_Manual_en.pdf) |
| STEP→sensor | x_s=−X, y_s=+Z, z_s=Y−21.08 (mm) | [derived from S-STEP + S-UM] |
| Power | 9–27 V (12 V rec.), 6.5 W; 18 W start ≈8 s; 14 W heating ≤10 min | [S] [S-UM §3.2](https://terra-1-g.djicdn.com/65c028cd298f4669a7f0e40e50ba1131/Mid-360S/UM/20260601/Livox_Mid-360s_User_Manual_en.pdf) |
| Network / sync | 100BASE-TX UDP; PTPv2 (IEEE 1588-2008), GPS PPS+GPRMC | [S] [S-SPEC](https://www.livoxtech.com/mid-360s/specs) |
| Point fields | x,y,z (mm or cm) or r,θ,φ; reflectivity 0–255; tag 8-bit; ns timestamp per packet (96 pts) | [S] [S-UM](https://terra-1-g.djicdn.com/65c028cd298f4669a7f0e40e50ba1131/Mid-360S/UM/20260601/Livox_Mid-360s_User_Manual_en.pdf), [WIKI-PROTO](https://livox-wiki-en.readthedocs.io/en/latest/tutorials/new_product/mid360/livox_eth_protocol_mid360.html) |
| Env. | −20–55 °C op., −40–70 °C storage, IP67, shock <30 g, vib <3 g | [S] [S-SPEC](https://www.livoxtech.com/mid-360s/specs), [S-FAQ](https://www.livoxtech.com/mid-360s/faq) |
| Scan pattern file | none for S; Mid-360 `mid360.csv` (800k az/zenith samples) | [M360 proxy] [M360-SIM](https://github.com/Livox-SDK/livox_laser_simulation) |

### Inferences
- Minimal Isaac Lab LiDAR config:
  - origin at O = 47 mm above the mounting face
  - elevation −7° to +52°, 360° azimuth
  - about 20,000 points per 0.1 s frame, sampled non-repetitively (replay the Mid-360 CSV pattern as a proxy)
  - min range 0.1 m, max output range 100 m, with a reflectivity-dependent dropout of about 40 m at 10%, shrinking toward the top of the FOV
  - Gaussian range noise σ ≈ 2 cm and angular noise σ ≈ 0.15°
  - IMU at (11.0, 23.29, −44.12) mm, 200 Hz

### Gaps
- The FOV profile of 10%-reflectivity range versus elevation is published only as a qualitative polar plot. Livox publishes no scan-pattern CSV or channel layout for the Mid-360S.
