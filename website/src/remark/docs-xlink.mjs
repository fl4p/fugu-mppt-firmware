// Warns when a page mentions a topic several times but never links the page that covers it.
// In the build it only warns, and pages served from the build cache are skipped; `npm run xlink` (scripts/docs-xlink.mjs) checks
// every page and exits 1 on a finding.
import path from 'node:path';
import {fileURLToPath} from 'node:url';
import {visit} from 'unist-util-visit';

const docsDir = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '../../docs');
const MIN_MENTIONS = 3;

// target page (relative to docs/) -> mention pattern, or [pattern, minimum mentions]. Keep patterns specific: a generic word
// ("profile", "telemetry", "dead time") matches pages that use it in another sense.
const TOPICS = {
  'internals/dcm-ringing.mdx': /\bDCM ring|switch-node ring|\bC_sw\b|snubber/gi,
  'internals/diode-emulation.md': /diode emulation|\bZCD\b|rectCtrlRatio|computeDCM/gi,
  'internals/rect-cal.md': /\brect-cal\b|rectifier timing calibration/gi,
  'internals/rect-offset.md': /rect_offset_ns|rect_offset_drv|rectifier timing correction/gi,
  'internals/rect-cal-signal.md': /Iout follows LS|sense follows LS/g,
  'lab/coil-inductance.md': /measure-coil|measure_coil|coil inductance/gi,
  'lab/switch-node-capacitance.md': /switch-node capacitance|node capacitance/gi,
  'internals/global-sweep.md': /global sweep/gi,
  'internals/perturb-observe.md': /\bP&O\b/gi,
  'internals/peak-scan.md': /peak scan/gi,
  'internals/ls-min-pulse.md': /minpulse-M|pwmRectMin/gi,
  'development/tls-heap.md': /MBEDTLS_DYNAMIC_BUFFER|TLS heap/g,
  'internals/near-probe.md': /scan_near|near-point probe/gi,
  'internals/substring-count.md': /pv_substrings|substring count/gi,
  'internals/signal-filters.md': /\bnotch\b|moving median|comb filter/gi,
  'internals/pwm-drivers.md': [/\bMCPWM\b|\bLEDC\b/gi, 6],
  'internals/control-loop.md': /\bloopRT\b|PD controller|VinCTRL|VoutCTRL|IoutCTRL|PowerCTRL/gi,
  'internals/lfp-longevity.md': /calendar ag|LFP longevity|cycle life/gi,
  'internals/lfp-calendar-aging.md': /calendar fade|storage SoC/gi,
  'internals/lfp-cycle-aging.md': /average SoC|depth of cycle/gi,
  'internals/lfp-charge-voltage.md': /float charg|float voltage|end-of-charge voltage/gi,
  'internals/lfp-temperature.md': /lithium plating/gi,
  'internals/charger.md': /top balanc/gi,
  'internals/hs-short-check.md': /high-side short|\bhs_clamp\b/gi,
  'internals/backflow-test.md': /selftest bflow|backflow switch test/gi,
  'internals/cv-hold.md': /CV hold/gi,
  'internals/load-step-cap.md': /load-step cap/gi,
  'internals/partial-charge-hold.md': /load-follow|partial-charge hold/gi,
  'internals/recharge-release.md': /recharge release/gi,
  'guide/charging/lfp-charging.md': /\bcv_eoc\b|\bcv_float\b|charge termination/gi,
  'guide/charging/bms-integration.md': /BMS (data|topic|feed|integration)|cell voltage/gi,
  'development/sync/beacon-sync.md': /\bbsync\b/gi,
  'development/sync/wired-sync.md': /\bwsync\b|wired sync/gi,
  'development/simulation.md': /\bvconv\b|mppt-sim|virtual converter/gi,
  'development/debugging/real-time-latency.md': /loop latency|flash auto-suspend/gi,
  'development/debugging/peek.md': /\bpeek(-struct)?\b/gi,
  'development/debugging/rtcount.md': /\brtcount\b/gi,
  'development/debugging/profiling.md': /sprofiler|\brtprof\b|profiling/gi,
  'guide/updating/ota-ble.md': /\bota-ble\b|\bota_ble\b|OTA over BLE/gi,
  'internals/ota.md': /pending verify|boot watchdog|rollback=VALID/gi,
  'internals/bms-feeds.md': /BMS advert|advert fallback/gi,
  'guide/usb-drive.md': /USB_MSC|USB config drive/gi,
  'reference/config/extport.md': /VE\.Direct|\bextport\b/gi,
  'guide/telemetry/index.md': [/InfluxDB|Home Assistant/gi, 5],
  'reference/services.md': /ServiceManager/gi,
  'guide/hardware/internal-adc.md': /internal ADC|ADC_ESP32_Cont/gi,
  'reference/config-editor.md': /conf-editor|config editor/gi,
  'lab/power-loop.md': /power-loop/gi,
  'lab/automated-bench-tests.md': /run_e2e|e2e test/gi,
  'development/bootguard.md': /bootguard|crash-loop guard/gi,
  'reference/ble/gatt.md': /\bGATT\b|\bNUS\b/gi,
  'development/wokwi.md': /Wokwi/gi,
};
// A link to one of these pages also counts as a link to the target.
const ALSO = {
  'internals/hs-short-check.md': ['internals/protection.md'],
  'internals/backflow-test.md': ['internals/protection.md'],
  'internals/charger.md': ['internals/cv-hold.md', 'internals/load-step-cap.md', 'internals/recharge-release.md', 'internals/partial-charge-hold.md', 'internals/bms-feeds.md'],
  'internals/cv-hold.md': ['internals/charger.md', 'internals/load-step-cap.md'],
  'internals/load-step-cap.md': ['internals/cv-hold.md', 'internals/charger.md'],
  'internals/lfp-longevity.md': ['internals/lfp-calendar-aging.md', 'internals/lfp-cycle-aging.md', 'internals/lfp-charge-voltage.md', 'internals/lfp-temperature.md'],
  'internals/lfp-calendar-aging.md': ['internals/lfp-longevity.md'],
  'internals/lfp-cycle-aging.md': ['internals/lfp-longevity.md'],
  'internals/lfp-charge-voltage.md': ['internals/lfp-longevity.md'],
  'internals/lfp-temperature.md': ['internals/lfp-longevity.md'],
  'internals/partial-charge-hold.md': ['internals/charger.md'],
  'internals/recharge-release.md': ['internals/charger.md'],
  'internals/global-sweep.md': ['internals/mppt-tracker.md'],
  'internals/perturb-observe.md': ['internals/mppt-tracker.md'],
  'internals/peak-scan.md': ['internals/mppt-tracker.md', 'internals/near-probe.md', 'internals/substring-count.md'],
  'internals/ls-min-pulse.md': ['internals/diode-emulation.md'],
  'internals/diode-emulation.md': ['internals/ls-min-pulse.md', 'internals/rect-offset.md'],
  'internals/rect-offset.md': ['internals/diode-emulation.md', 'internals/rect-cal.md'],
  'internals/rect-cal.md': ['internals/rect-offset.md', 'internals/rect-cal-signal.md'],
  'internals/rect-cal-signal.md': ['internals/rect-cal.md'],
  'development/tls-heap.md': ['guide/getting-started/build-options.md'],
  'internals/near-probe.md': ['internals/peak-scan.md', 'internals/mppt-tracker.md'],
  'internals/substring-count.md': ['internals/peak-scan.md', 'internals/mppt-tracker.md'],
  'development/simulation.md': ['reference/config/vconv.md'],
  'development/sync/beacon-sync.md': ['development/sync/index.md', 'reference/config/sync.md'],
  'development/sync/wired-sync.md': ['development/sync/index.md'],
  'guide/telemetry/index.md': ['reference/telemetry-fields.md', 'reference/config/tele.md'],
  'guide/charging/bms-integration.md': ['reference/config/mqtt.md', 'internals/bms-feeds.md'],
  'guide/updating/ota-ble.md': ['reference/ble/ota.md'],
};
// Pages that list every topic in passing (command and flag references) are exempt.
const EXEMPT = new Set(['reference/console.md', 'development/binary-size.md']);

const norm = (p) => p.replace(/\\/g, '/');

export function check(tree, filePath) {
  const rel = norm(path.relative(docsDir, filePath));
  if (rel.startsWith('..') || EXEMPT.has(rel)) return null;
  const linked = new Set();
  let text = '';
  visit(tree, (node) => {
    if (node.type === 'link' && node.url && !/^[a-z]+:/i.test(node.url)) {
      const u = node.url.split('#')[0];
      if (u) linked.add(norm(path.relative(docsDir, path.resolve(path.dirname(filePath), u))));
    }
    if (node.type === 'text' || node.type === 'inlineCode') text += node.value + '\n';
  });
  const missing = [];
  for (const [target, spec] of Object.entries(TOPICS)) {
    const [re, min] = Array.isArray(spec) ? spec : [spec, MIN_MENTIONS];
    if (target === rel || linked.has(target) || (ALSO[target] || []).some((a) => a === rel || linked.has(a))) continue;
    const n = (text.match(re) || []).length;
    if (n >= min) missing.push(`${target} (${n}×)`);
  }
  return missing.length ? `[docs-xlink] ${rel}: mentions without a link to ${missing.join(', ')}` : null;
}

export {docsDir};

export default function docsXlink() {
  return (tree, file) => {
    const msg = check(tree, file.path);
    if (msg) console.warn(msg);
  };
}
