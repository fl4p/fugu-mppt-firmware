*this document is an LLM generated placeholder*

# Setup wizard: installer terminology and flow survey

Scope: wording and flow conventions of common solar charge controller and BMS apps, used to relabel
`etc/config-tool/setup.html`. Public manuals and vendor documentation only; no app was decompiled, and no
vendor's visual design was copied. Accessed 2026-12-02.

## Sources

| # | Source | URL | Access |
|---|--------|-----|--------|
| 1 | Victron, BlueSolar/SmartSolar MPPT manual, ch. 5 "Configuration and settings" | https://www.victronenergy.com/media/pg/Manual_BlueSolar_MPPT_75-10_up_to_100-20/en/configuration-and-settings.html | curl, Chrome UA, full HTML |
| 2 | VictronConnect manual, 3.1 "Bluetooth Smart - Pairing and Connecting" | https://www.victronenergy.com/media/pg/VictronConnect_app/en/connecting.html | curl, full HTML |
| 3 | VictronConnect changelog | https://www.victronenergy.com/live/victronconnect:beta | search snippet only (not fetched) |
| 4 | EPEVER Tracer AN manual V2.6 | https://www.epever.com/wp-content/uploads/2021/05/Tracer-AN-Manual-EN-V2.6.pdf | curl, PDF, pdftotext |
| 5 | Renogy Rover 20A manual (with BT-1 module manual), Amazon-hosted PDF | https://m.media-amazon.com/images/I/B1D21ZuCzwL.pdf | curl, PDF, pdftotext |
| 6 | Votronic MPP 165/250/350/430 installation and operating manual | https://www.photonicuniverse.com/upload/file/Manuals/Votronic/MPP165_250_350_430_user_manual.pdf | curl, PDF, pdftotext |
| 7 | JK Smart BMS JK-B1A8S20P/JK-B2A8S20P user manual | https://altergrid.co.za/wp-content/uploads/2023/08/JK-BMS-4-8S-Manual.pdf | curl, PDF, pdftotext |

Not covered: Studer/Xcom, the JBD/Xiaoxiang app (no public manual found in one search), Renogy DC Home app
screens (only forum and blog hits). Source 3 was read from the search snippet only.

## Findings per vendor

- **Victron** [1]: a "Battery preset" picks factory or user-defined charge algorithms; the per-setting names are
  "Absorption voltage", "Float voltage", "Re-bulk voltage offset" (added to the float voltage to restart bulk),
  "Tail current" (amps; ends absorption after one minute below it), "Max charge current" ("by default set to the
  maximum solar charge current; use this setting to reduce the charge current"), "Low temperature cut-off" (only
  active with a battery temperature reading from the network, similar to our MQTT temperature source). Voltage and
  timing details sit behind "Expert mode", off by default, with the caution that the defaults "work well for
  almost all installations". The changelog [3] notes "Require confirmation when user changes the battery voltage".
  Bluetooth [2]: "Enter the PIN code", printed on a sticker, default 000000; changing the PIN after connecting.
- **EPEVER** [4]: "Battery type" (Sealed, Gel, Flooded, User, LiFePO4 User); voltages are only editable under
  "USE"/User. Names: "Boost charging voltage" (= absorption), "Float charging voltage", "Boost reconnect charging
  voltage", "Charging limit voltage", "Over voltage disconnect voltage". All values given for a 12 V system,
  "double the values in the 24V system".
- **Renogy** [5]: "battery USER mode" unlocks "Equalizing voltage, Boost voltage, Floating charging voltage,
  over-discharge return voltage, Over-discharge voltage"; Li mode is "programmed for 12.8V Lithium Iron Phosphate
  (LFP) Battery only"; equalization must not be used on lithium.
- **Votronic** [6]: DIP switches select "Lead Battery or Lithium LiFePO4 Battery", then a "characteristic line of
  charging" (IU1oU2). Low-temperature protection for LiFePO4 below 0 °C; "Only use complete batteries with BMS".
- **JK BMS** [7]: "Cell Count: please set the value accurately before use, otherwise the BMS will not work
  properly", "Battery Capacity(Ah): the design capacity", "Charge UTP(℃)" (charge under-temperature protection),
  "Cell OVP(V)". Bluetooth connection password (default 1234) is separate from the settings password.

## Terminology map

| Fugu key | Meaning in Fugu | Common installer term | Label in the wizard |
|----------|-----------------|-----------------------|---------------------|
| (cell count) | ⌊vout_max / cv_eoc⌋ | JK "Cell Count"; Victron/EPEVER use system voltage 12/24/48 V | "Cells in series", with "8 cells, 25.6 V nominal (24 V system)" |
| `vout_max` | pack charge-target ceiling, cells × cv_eoc | Victron "Absorption voltage", EPEVER/Renogy "Boost (charging) voltage" | "Absorption voltage, pack" |
| `cv_eoc` | per-cell end of charge on the highest cell at tail current | no direct equivalent (BMS "Cell OVP" is a protection limit, not this) | "End-of-charge voltage, highest cell"; plate: "Charge ends at 3.57 V on the highest cell" |
| `cv_float` | per-cell float | "Float voltage" (pack, in apps) | "Float voltage, per cell"; plate also shows the pack value n × cv_float, which is the float target after termination when `vout_max_fallback` is unset (the wizard removes it) |
| `tail_c_rate` | tail current as a C-rate | Victron "Tail current" (amps) | "Tail current, C-rate"; plate shows "0.05 C = 14 A" from the entered capacity |
| `recharge_dod` | share of capacity discharged since full that releases termination | Victron "Re-bulk voltage offset", EPEVER "Boost reconnect charging voltage" (both voltages) | "Recharge after, share of capacity used"; plate: "20 % of capacity used". Not relabelled as a voltage |
| `ibat_max` | battery charge current limit | Victron "Max charge current" | "Max charge current" |
| `bat_c` | pack capacity | JK "Battery Capacity(Ah)" | "Battery capacity" |
| `bat_temp_min` | no charging below this pack temperature | Victron "Low temperature cut-off", JK "Charge UTP" | "Low temperature cut-off" (step 4 title) |
| `bat_temp_derate` / `bat_temp_max` | current derating start / zero | "High temperature ..." | "High temperature derating from", "High temperature cut-off" |
| chemistry preset | per-cell values by chemistry | Victron "Battery preset", EPEVER/Renogy/Votronic "Battery type" | "Battery type" drop-down; "LFP preset values" disclosure |
| Bluetooth setup code | 6-digit pairing code, first pairing open | Victron "PIN code" | "Bluetooth pairing PIN ... the controller's 6-digit setup code" |
| BMS over MQTT | cell/current/temperature topics | Victron "managed battery" / DVCC; JK "BMS" | "BMS connection", "BMS over MQTT" |

The Review table keeps the raw key under every label (e.g. "Absorption voltage, pack" / `vout_max`) for
traceability.

## Conventions adopted

- **Battery type and preset**: chemistry picks a read-only preset, as with Victron's factory presets and EPEVER's
  battery types. The preset's values are shown, not hidden.
- **Expert settings behind a disclosure**: the per-cell preset values sit in a collapsed "LFP preset values"
  block; changing them is left to the configuration editor (the equivalent of expert mode). The wizard does not
  offer in-place expert editing, so no new value can bypass the existing checks.
- **System voltage hint**: the cell count field says "4 for a 12 V LFP pack, 8 for 24 V, 16 for 48 V", and the
  plate shows nominal pack voltage with the 12/24/48 V system name, since apps speak in system voltage.
- **Confirmation of the battery size** (Victron changelog [3], JK's cell count warning [7]): the cell count
  confirmation stays mandatory.
- **Summary before write**: Victron and EPEVER write each setting immediately. The wizard instead shows a summary
  plate plus the full key table and writes on "Write to controller", which suits the staged commit.

## Conventions rejected

- **Equalization**: not applicable to LFP (Renogy [5] warns against it on lithium); no field.
- **Voltage-offset re-bulk**: our recharge trigger is a depth of discharge, so the Victron/EPEVER voltage term is
  not used for it.
- **Per-setting immediate write**: rejected for the staged, verified commit.
- **User-defined presets**: no storage on the page; out of scope.
