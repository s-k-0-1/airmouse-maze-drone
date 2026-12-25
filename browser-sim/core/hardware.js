// The simulated aircraft. src: "yours" = part you named, "listed" = weight found in a datasheet or shop listing,
// "assumed" = my estimate. Weigh the real parts and edit the grams here; everything else follows.
export const PARTS = [
  { id: 'fc', name: 'TBS Lucid H7', role: 'Flight controller (ArduPilot target TBS_LUCID_H7)', g: 7, yours: true, src: 'listed' },
  { id: 'jetson', name: 'Jetson Orin', role: 'Navigation, mapping, survivor detection', g: 180, yours: true, src: 'assumed' },
  { id: 'lidar', name: 'RPLIDAR A1', role: '360° laser scanner, 12 m, 5.5 Hz', g: 170, yours: true, src: 'listed' },
  { id: 'd455', name: 'RealSense D455', role: 'Colour and depth camera, tilted down 24°', g: 110, yours: true, src: 'assumed' },
  { id: 'frame', name: '7" carbon frame', role: '320 mm motor to motor', g: 143.5, src: 'listed' },
  { id: 'guards', name: 'Propeller guards', role: 'Required by rule 8.30', g: 120, src: 'assumed' },
  { id: 'motors', name: '4 × 2807 1300KV motors', role: '2.1 kg max thrust each on 6S', g: 188, src: 'listed' },
  { id: 'props', name: '4 × 7" propellers', role: '178 mm diameter', g: 32, src: 'assumed' },
  { id: 'esc', name: '4-in-1 ESC', role: 'Drives the motors', g: 15, src: 'assumed' },
  { id: 'battery', name: '6S 5000 mAh battery', role: '111 Wh', g: 700, src: 'assumed' },
  { id: 'misc', name: 'Wiring, regulator, radio, mounts', role: 'Everything else', g: 130, src: 'assumed' },
];
const mass = PARTS.reduce((s, p) => s + p.g, 0) / 1000;
const D = Math.PI / 180;
export const HW = {
  mass, inertia: [0.011, 0.013, 0.021],
  arm: 0.32 / 2 / Math.SQRT2, guardR: 0.099, legs: 0.09,
  maxThrust: 2.1 * 9.81, maxOmega: 20000 * 2 * Math.PI / 60, motorTau: 0.03, torqueRatio: 0.013,
  propArea: Math.PI * 0.0889 ** 2, propEff: 0.5, avionicsW: 30, battWh: 111, battUsable: 0.8, drag: 0.35,
  // IMU: ICM42688 class part. Vibration multiplier is an assumption.
  imu: { hz: 200, gyroND: 0.0028 * D, accND: 70e-6 * 9.81, vib: 8, gyroBias: 0.008, accBias: 0.10, gyroWalk: 2e-5, accWalk: 2e-4 },
  lidar: { hz: 5.5, rays: 480, min: 0.15, max: 12, s0: 0.008, s1: 0.005, drop: 0.01, off: [0, 0, 0.07] },
  depth: { hz: 10, w: 64, h: 42, hfov: 86, vfov: 57, min: 0.6, max: 6, baseline: 0.095, fpx: 447, disp: 0.2, pitch: 24, off: [0.12, 0, 0] },
  vio: { hz: 30, max: 36, px: 0.5, outlier: 0.02, range: 6 },
  // Stand-in for a trained person detector on the Jetson: rates are assumptions until you test a real network.
  detector: { hit: 0.85, full: 25, minPx: 8, clutterFalse: 0.03 },
};
