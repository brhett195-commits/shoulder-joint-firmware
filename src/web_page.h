// The control page HTML/CSS/JS lives in its own header, not in the .ino.
//
// Why: Arduino's sketch preprocessor only runs its auto-prototype-generation
// pass over .ino files, and its scanner (ctags-based, not a real C++ parser)
// gets confused by the JavaScript "function foo() {" declarations inside this
// raw string literal — it doesn't know they're inside a string, so it tries
// to generate bogus C++ prototypes from them and the build fails with
// "'function' does not name a type". Headers (.h/.cpp) are NOT preprocessed
// that way, so keeping this page here sidesteps the bug entirely. Don't move
// this back into the .ino.
#pragma once
#include <Arduino.h>

const char PAGE_HTML[] PROGMEM = R"HTML(
<!DOCTYPE html>
<html>
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Shoulder Joint Control</title>
<style>
  body { font-family: -apple-system, sans-serif; max-width: 480px; margin: 20px auto; padding: 0 16px; background:#111; color:#eee; }
  h1 { font-size: 1.2em; }
  .warn { background:#442222; border:1px solid #a33; padding:10px; border-radius:8px; font-size:0.85em; margin-bottom:16px; }
  .card { background:#1c1c1c; border-radius:10px; padding:16px; margin-bottom:16px; }
  label { display:block; margin-bottom:6px; font-weight:600; }
  input[type=range] { width:100%; }
  input[type=number] { width:100%; box-sizing:border-box; padding:8px; border-radius:6px; border:1px solid #555; background:#222; color:#eee; }
  .row { display:flex; justify-content:space-between; font-size:0.9em; color:#aaa; }
  .modebtns button { flex:1; padding:10px; margin-right:8px; border-radius:8px; border:1px solid #555; background:#222; color:#eee; }
  .modebtns button.active { background:#2a6; border-color:#2a6; color:#fff; }
  .modebtns { display:flex; margin-bottom:12px; }
  #stop { width:100%; padding:16px; font-size:1.1em; font-weight:bold; background:#a22; color:#fff; border:none; border-radius:10px; }
  .action { width:100%; padding:12px; margin-top:14px; background:#2868b2; color:#fff; border:none; border-radius:8px; font-weight:700; }
  .status { font-size:0.9em; color:#aaa; margin-top:8px; }
  .disconnected { color:#f66; font-weight:bold; }
  .encoderwarn { color:#fc6; font-weight:bold; }
  .calread { font-size:0.85em; color:#aaa; margin-top:8px; }
  .checklabel { font-size:0.9em; font-weight:500; margin-top:14px; }
  .angleSliderWrap { position:relative; margin-top:32px; }
  .angleSliderWrap #angle { position:relative; z-index:2; margin:0; }
  .currentAngleMarker { position:absolute; left:50%; top:3px; width:3px; height:22px; background:#35d07f; border-radius:2px; z-index:3; pointer-events:none; }
  .currentAngleMarker::after { content:""; position:absolute; width:10px; height:10px; left:50%; top:50%; transform:translate(-50%,-50%); border-radius:50%; background:#35d07f; border:2px solid #102b1c; }
  .currentAngleMarker span { position:absolute; bottom:25px; left:0; transform:translateX(-50%); white-space:nowrap; padding:3px 6px; border-radius:5px; background:#174b30; color:#aef3cb; font-size:0.75em; font-weight:700; }
  #targetAngleReadout { color:#75baff; font-weight:700; }
  .exactTarget { display:flex; align-items:center; justify-content:center; gap:7px; margin-top:10px; color:#aaa; font-size:0.85em; font-weight:600; }
  .exactTarget input { width:82px; padding:6px; text-align:center; }
</style>
</head>
<body>
<h1>Shoulder Joint Control</h1>
<div class="warn">No e-stop wired yet. Angle comes from the AS5600 over I²C (SDA GPIO21, SCL GPIO22). Keep a hand near the motor-power disconnect and test first at low duty.</div>

<div class="card">
  <div class="modebtns">
    <button id="btnManual" class="active" onclick="setMode('manual')">Manual Speed</button>
    <button id="btnAngle" onclick="setMode('angle')">Target Angle</button>
    <button id="btnSweep" onclick="setMode('sweep')">Sweep Test</button>
  </div>

  <div id="manualPanel">
    <label>Speed (duty, -255 reverse … 255 forward)</label>
    <input type="range" id="speed" min="-255" max="255" value="0">
    <div class="row"><span>-255</span><span id="speedVal">0</span><span>255</span></div>
    <div class="calread">Direct open-loop control: negative drives LPWM and positive drives RPWM. The encoder angle and automatic ±90° range do not limit Manual Speed. Watch the physical stops.</div>
    <div class="status" id="manualStatus">requested: 0 | RPWM: 0 | LPWM: 0</div>
  </div>

  <div id="anglePanel" style="display:none">
    <div class="calread" style="margin-bottom:12px">Choose an angle relative to your set middle/0° point and a speed, then press Move. The automatic range is −90° to +90°.</div>

    <label>Actual angle and target angle</label>
    <div class="angleSliderWrap">
      <input type="range" id="angle" min="-90" max="90" step="0.1" value="0" aria-label="Target joint angle">
      <div class="currentAngleMarker" id="currentAngleMarker"><span id="currentAngleBubble">Actual: --°</span></div>
    </div>
    <div class="row"><span id="angleMinLabel">-90</span><span id="targetAngleReadout">Target: 0.0°</span><span id="angleMaxLabel">90</span></div>
    <div class="calread">Green marker = actual joint angle. Drag the slider thumb to choose the target, then press Move.</div>
    <label class="exactTarget">Exact target <input type="number" id="angleNumber" min="-90" max="90" step="0.1" value="0.0"> degrees</label>

    <label style="margin-top:16px">Move speed (1 slow – 255 fast)</label>
    <input type="range" id="angleSpeed" min="1" max="255" value="100">
    <div class="row"><span>1</span><span id="angleSpeedVal">100</span><span>255</span></div>

    <button class="action" onclick="moveToAngle()">Move to Target Angle</button>
    <div class="status" id="angleMoveStatus">ready</div>
  </div>

  <div id="sweepPanel" style="display:none">
    <div class="calread" style="margin-bottom:12px">Repeatability test using one fixed home angle. The test first returns to that home; every repetition then moves by the selected amount, pauses for measurement, and returns to the same fixed home without rebasing.</div>

    <label>Out-and-back travel (degrees)</label>
    <input type="range" id="sweepTravel" min="-90" max="90" step="0.1" value="30">
    <div class="row"><span id="sweepTravelMin">-90.0</span><span id="sweepTravelVal">+30.0</span><span id="sweepTravelMax">90.0</span></div>

    <label style="margin-top:16px">Sweep speed (1 slow – 255 fast)</label>
    <input type="range" id="sweepSpeed" min="1" max="255" value="80">
    <div class="row"><span>1</span><span id="sweepSpeedVal">80</span><span>255</span></div>

    <label style="margin-top:16px">Pause at turnaround for measuring (seconds)</label>
    <input type="range" id="sweepPause" min="0" max="60" step="0.1" value="2">
    <div class="row"><span>0.0</span><span id="sweepPauseVal">2.0 s</span><span>60.0</span></div>

    <label style="margin-top:16px">Number of complete out-and-back sweeps</label>
    <input type="range" id="sweepRepeats" min="1" max="50" step="1" value="1">
    <div class="row"><span>1</span><span id="sweepRepeatsVal">1 sweep</span><span>50</span></div>

    <button class="action" onclick="setSweepHome()" style="background:#444">Set Current Angle as Fixed Sweep Home</button>
    <div class="calread" id="sweepHomeReadout">fixed home: not set (first run will set it)</div>

    <button class="action" onclick="runSweep()">Run Repeatability Test</button>
    <div class="status" id="sweepStatus">ready</div>
  </div>
</div>

<div class="card">
  <label>Joint middle / 0° point</label>
  <div class="calread">Use Manual Speed to place the joint at the physical middle of its 180° travel, stop it, then set that position to 0°. Target Angle and Sweep will use −90° to +90° around this middle. Set it again after every ESP32 restart.</div>
  <button class="action" onclick="setCenterZero()">Set Current Position as Middle (0°)</button>
  <div class="status" id="centerStatus">middle not set since startup</div>
  <label class="checklabel"><input type="checkbox" id="reverseAuto"> Start with reversed automatic motor direction</label>
  <div class="calread">If this starting polarity is wrong, the controller now stops, corrects it once, and continues. The checkbox updates to the learned direction. Manual direction is unchanged.</div>
</div>

<div class="card">
  <label>Joint encoder (AS5600 I²C at 0x36)</label>
  <div class="calread" style="margin-bottom:8px">SDA GPIO21, SCL GPIO22 at 100 kHz. Brief dropouts hold motor duty at zero and retry without resetting the bus or cancelling the move.</div>
  <div class="status" id="shaftStatus" style="margin-top:0">angle: -- deg | velocity: -- deg/s</div>
</div>

<button id="stop" onclick="stopMotor()">STOP</button>

<div class="status" id="status">connecting...</div>

<script>
let selectedPanel = 'manual';
let latestJointAngle = 0;
let haveJointAngle = false;
let missed = 0;
let draggingAngle = false;
let draggingSweepTravel = false;
let lastDirectionCorrectionCount = 0;
let lastControlCommandId = 0;

const THROTTLE_MS = 80;

function controlUrl(url) {
  // Date-based IDs survive page reloads. The extra counter makes commands
  // unique when multiple slider events happen during the same millisecond.
  lastControlCommandId = Math.max(lastControlCommandId + 1, Date.now() * 1000);
  const separator = url.includes('?') ? '&' : '?';
  return url + separator + 'cmd=' + lastControlCommandId + '&_=' + Date.now();
}

function updateTargetAngleReadout(value) {
  document.getElementById('targetAngleReadout').innerText =
    'Target: ' + Number(value).toFixed(1) + '°';
  const exactInput = document.getElementById('angleNumber');
  if (document.activeElement !== exactInput) {
    exactInput.value = Number(value).toFixed(1);
  }
}

function updateCurrentAngleMarker(angle, minAngle, maxAngle, readingValid) {
  const span = maxAngle - minAngle;
  const percent = span > 0
    ? Math.min(100, Math.max(0, ((angle - minAngle) / span) * 100))
    : 50;
  const marker = document.getElementById('currentAngleMarker');
  const bubble = document.getElementById('currentAngleBubble');
  marker.style.left = percent + '%';
  bubble.innerText = (readingValid ? 'Actual: ' : 'Last: ') + Number(angle).toFixed(1) + '°';
  bubble.style.transform = percent < 12
    ? 'translateX(0)'
    : percent > 88 ? 'translateX(-100%)' : 'translateX(-50%)';
}

function throttle(fn, intervalMs) {
  let lastCall = 0;
  let timer = null;
  let pendingArgs = null;
  const throttled = (...args) => {
    const remaining = intervalMs - (Date.now() - lastCall);
    if (remaining <= 0) {
      lastCall = Date.now();
      fn(...args);
    } else {
      pendingArgs = args;
      if (!timer) timer = setTimeout(() => {
        lastCall = Date.now();
        timer = null;
        fn(...pendingArgs);
      }, remaining);
    }
  };
  throttled.cancel = () => {
    if (timer) clearTimeout(timer);
    timer = null;
    pendingArgs = null;
  };
  return throttled;
}

function setMode(panel) {
  throttledSendManual.cancel();
  selectedPanel = panel;
  document.getElementById('btnManual').className = panel === 'manual' ? 'active' : '';
  document.getElementById('btnAngle').className = panel === 'angle' ? 'active' : '';
  document.getElementById('btnSweep').className = panel === 'sweep' ? 'active' : '';
  document.getElementById('manualPanel').style.display = panel === 'manual' ? '' : 'none';
  document.getElementById('anglePanel').style.display = panel === 'angle' ? '' : 'none';
  document.getElementById('sweepPanel').style.display = panel === 'sweep' ? '' : 'none';

  // Selecting a control panel always cancels the previous motion. Sliders in
  // the angle panels only configure a move; their buttons actually start it.
  fetch(controlUrl('/stop'), {cache:'no-store'}).catch(()=>{});
  document.getElementById('speed').value = 0;
  document.getElementById('speedVal').innerText = '0';
  if (panel === 'angle' && haveJointAngle && !draggingAngle) {
    const slider = document.getElementById('angle');
    slider.value = Math.min(Math.max(latestJointAngle, Number(slider.min)), Number(slider.max));
    updateTargetAngleReadout(slider.value);
  }
}

function sendManual(value) {
  if (selectedPanel !== 'manual') return;
  const status = document.getElementById('manualStatus');
  status.innerText = 'sending duty ' + value + '...';
  fetch(controlUrl('/manual?duty=' + encodeURIComponent(value)), {cache:'no-store'})
    .then(async response => {
      const accepted = await response.text();
      if (!response.ok) throw new Error(accepted);
      status.innerText = 'ESP accepted duty: ' + accepted;
    })
    .catch(error => {
      status.innerHTML = '<span class="disconnected">manual command failed: ' + error.message + '</span>';
    });
}
const throttledSendManual = throttle(sendManual, THROTTLE_MS);

async function runCommand(url, statusElement) {
  try {
    const response = await fetch(controlUrl(url), {cache:'no-store'});
    const message = await response.text();
    if (!response.ok) throw new Error(message);
    if (statusElement) statusElement.innerText = 'command accepted';
  } catch (error) {
    if (statusElement) statusElement.innerHTML = '<span class="disconnected">' + error.message + '</span>';
  }
}

function moveToAngle() {
  const target = document.getElementById('angle').value;
  const speed = document.getElementById('angleSpeed').value;
  const reverse = document.getElementById('reverseAuto').checked ? '1' : '0';
  const status = document.getElementById('angleMoveStatus');
  status.innerText = 'starting...';
  runCommand('/moveToAngle?angle=' + encodeURIComponent(target) + '&speed=' + encodeURIComponent(speed) + '&reverse=' + reverse, status);
}

function runSweep() {
  const travel = document.getElementById('sweepTravel').value;
  const speed = document.getElementById('sweepSpeed').value;
  const pauseMs = Math.round(Number(document.getElementById('sweepPause').value) * 1000);
  const repeats = document.getElementById('sweepRepeats').value;
  const reverse = document.getElementById('reverseAuto').checked ? '1' : '0';
  const status = document.getElementById('sweepStatus');
  status.innerText = 'starting...';
  runCommand('/startSweep?travel=' + encodeURIComponent(travel) + '&speed=' + encodeURIComponent(speed) + '&pauseMs=' + pauseMs + '&repeats=' + repeats + '&reverse=' + reverse, status);
}

function setSweepHome() {
  runCommand('/setSweepHome', document.getElementById('sweepStatus'));
}

function stopMotor() {
  throttledSendManual.cancel();
  document.getElementById('speed').value = 0;
  document.getElementById('speedVal').innerText = '0';
  document.getElementById('angleMoveStatus').innerText = 'stopped';
  document.getElementById('sweepStatus').innerText = 'stopped';
  fetch(controlUrl('/stop'), {cache:'no-store'}).catch(()=>{});
}

function setCenterZero() {
  const status = document.getElementById('centerStatus');
  status.innerText = 'setting current position as middle...';
  runCommand('/zero', status);
}

document.getElementById('speed').addEventListener('input', (event) => {
  document.getElementById('speedVal').innerText = event.target.value;
  throttledSendManual(event.target.value);
});
document.getElementById('speed').addEventListener('change', (event) => {
  throttledSendManual.cancel();
  sendManual(event.target.value);
});
document.getElementById('angle').addEventListener('input', (event) => {
  updateTargetAngleReadout(event.target.value);
});
document.getElementById('angleNumber').addEventListener('input', (event) => {
  if (event.target.value === '') return;
  const value = Number(event.target.value);
  if (!Number.isFinite(value)) return;
  const slider = document.getElementById('angle');
  slider.value = Math.min(Math.max(value, Number(slider.min)), Number(slider.max));
  document.getElementById('targetAngleReadout').innerText =
    'Target: ' + Number(slider.value).toFixed(1) + '°';
});
document.getElementById('angleNumber').addEventListener('change', (event) => {
  const slider = document.getElementById('angle');
  event.target.value = Number(slider.value).toFixed(1);
});
document.getElementById('angleSpeed').addEventListener('input', (event) => {
  document.getElementById('angleSpeedVal').innerText = event.target.value;
});
document.getElementById('sweepTravel').addEventListener('input', (event) => {
  const value = Number(event.target.value);
  document.getElementById('sweepTravelVal').innerText = (value > 0 ? '+' : '') + value.toFixed(1);
});
document.getElementById('sweepSpeed').addEventListener('input', (event) => {
  document.getElementById('sweepSpeedVal').innerText = event.target.value;
});
document.getElementById('sweepPause').addEventListener('input', (event) => {
  document.getElementById('sweepPauseVal').innerText = Number(event.target.value).toFixed(1) + ' s';
});
document.getElementById('sweepRepeats').addEventListener('input', (event) => {
  const repeats = Number(event.target.value);
  document.getElementById('sweepRepeatsVal').innerText = repeats + (repeats === 1 ? ' sweep' : ' sweeps');
});
document.getElementById('angle').addEventListener('pointerdown', () => draggingAngle = true);
document.getElementById('angle').addEventListener('pointerup', () => draggingAngle = false);
document.getElementById('sweepTravel').addEventListener('pointerdown', () => draggingSweepTravel = true);
document.getElementById('sweepTravel').addEventListener('pointerup', () => draggingSweepTravel = false);

function updateSweepRange(data) {
  if (data.sweepPhase !== 'idle' || draggingSweepTravel) return;
  const slider = document.getElementById('sweepTravel');
  const sweepBase = data.sweepHomeSet ? data.sweepHome : data.angle;
  const minTravel = Math.ceil((data.minDeg - sweepBase) * 10) / 10;
  const maxTravel = Math.floor((data.maxDeg - sweepBase) * 10) / 10;
  slider.min = minTravel;
  slider.max = maxTravel;
  document.getElementById('sweepTravelMin').innerText = minTravel.toFixed(1);
  document.getElementById('sweepTravelMax').innerText = maxTravel.toFixed(1);

  let value = Math.min(Math.max(Number(slider.value), minTravel), maxTravel);
  if (Math.abs(value) < 0.5 && maxTravel >= 0.5) value = Math.min(30, maxTravel);
  else if (Math.abs(value) < 0.5 && minTravel <= -0.5) value = Math.max(-30, minTravel);
  slider.value = value;
  document.getElementById('sweepTravelVal').innerText = (value > 0 ? '+' : '') + value.toFixed(1);
}

function poll() {
  fetch('/status?_=' + Date.now(), {cache:'no-store'}).then(response => response.json()).then(data => {
    missed = 0;
    latestJointAngle = data.angle;
    haveJointAngle = data.shaftOk && data.encoderLatestReadValid;

    document.getElementById('status').innerHTML =
      'mode: ' + data.mode + ' | duty: ' + data.duty + ' | angle: ' + data.angle.toFixed(1) + ' deg' +
      (data.mode === 'angle' ? ' | target: ' + data.target.toFixed(1) : '') +
      (data.mode === 'sweep' ? ' | ' + data.sweepPhase : '') +
      (data.positionNotice ? ' | <span class="encoderwarn">' + data.positionNotice + '</span>' : '') +
      (data.positionFault ? ' | <span class="disconnected">' + data.positionFault + '</span>' : '');

    if (data.automaticDirectionCorrectionCount > lastDirectionCorrectionCount) {
      document.getElementById('reverseAuto').checked = data.automaticDirectionSign < 0;
    }
    lastDirectionCorrectionCount = data.automaticDirectionCorrectionCount;

    document.getElementById('centerStatus').innerText = data.centerZeroSet
      ? 'middle set | automatic workspace: −90.0° to +90.0°'
      : 'middle not set since startup — place the joint at center and set 0°';

    const angleSlider = document.getElementById('angle');
    angleSlider.min = data.minDeg;
    angleSlider.max = data.maxDeg;
    const angleNumber = document.getElementById('angleNumber');
    angleNumber.min = data.minDeg;
    angleNumber.max = data.maxDeg;
    document.getElementById('angleMinLabel').innerText = data.minDeg.toFixed(1);
    document.getElementById('angleMaxLabel').innerText = data.maxDeg.toFixed(1);
    updateCurrentAngleMarker(data.angle, data.minDeg, data.maxDeg, haveJointAngle);
    if (!draggingAngle) {
      angleSlider.value = Math.min(Math.max(Number(angleSlider.value), data.minDeg), data.maxDeg);
      updateTargetAngleReadout(angleSlider.value);
    }

    const encoderStatusHex = '0x' + Number(data.encoderStatus).toString(16).toUpperCase().padStart(2, '0');
    const readStats = 'read age: ' + data.encoderReadAgeMs + ' ms | valid: ' + data.encoderValidReads + ' | rejected: ' + data.encoderRejectedReads +
      '<br>retries: ' + data.encoderRetries + ' | consecutive failures: ' + data.encoderConsecutiveFailures;
    if (!data.encoderBusOk) {
      document.getElementById('shaftStatus').innerHTML =
        '<span class="disconnected">ESP32 I²C bus failed to initialize</span>';
    } else if (!data.encoderDeviceDetected) {
      document.getElementById('shaftStatus').innerHTML =
        '<span class="disconnected">No AS5600 response at I²C address 0x36</span>' +
        '<br>' + data.encoderFaultReason + ' | ' + readStats;
    } else if (data.shaftOk && data.encoderLatestReadValid) {
      const errorText = data.positionErrorValid ? data.positionError.toFixed(2) + '°' : 'n/a';
      document.getElementById('shaftStatus').innerHTML =
        'raw: ' + data.encoderRawCount + ' → raw angle: ' + data.encoderRawAngle.toFixed(2) + '° → joint angle: ' + data.angle.toFixed(2) + '°' +
        '<br>error: ' + errorText + ' → duty: ' + data.duty + ' | velocity: ' + data.shaftVelocity.toFixed(1) + '°/s' +
        '<br>status: ' + encoderStatusHex + ' | ' + data.encoderFaultReason + ' | ' + readStats;
    } else if (data.encoderDropoutGrace) {
      document.getElementById('shaftStatus').innerHTML =
        '<span class="encoderwarn">Brief AS5600 read missed — holding zero and retrying</span>' +
        '<br>' + data.encoderFaultReason + ' | status: ' + encoderStatusHex + ' | ' + readStats;
    } else {
      document.getElementById('shaftStatus').innerHTML =
        '<span class="disconnected">AS5600 reading invalid — automatic duty held at zero</span>' +
        '<br>' + data.encoderFaultReason + ' | status: ' + encoderStatusHex + ' | ' + readStats;
    }

    if (selectedPanel === 'manual') {
      document.getElementById('manualStatus').innerText =
        'requested: ' + data.manualDuty + ' | RPWM: ' + data.rpwmDuty + ' | LPWM: ' + data.lpwmDuty;
    }

    if (data.positionFault) {
      const faultHtml = '<span class="disconnected">' + data.positionFault + '</span>';
      document.getElementById('angleMoveStatus').innerHTML = faultHtml;
      document.getElementById('sweepStatus').innerHTML = faultHtml;
    } else if (data.mode === 'angle') {
      document.getElementById('angleMoveStatus').innerText =
        'current: ' + data.angle.toFixed(1) + '° | target: ' + data.target.toFixed(1) + '° | speed: ' + data.angleMoveDuty +
        (data.positionNotice ? ' | ' + data.positionNotice : '');
    }

    updateSweepRange(data);
    document.getElementById('sweepHomeReadout').innerText = data.sweepHomeSet
      ? 'fixed home: ' + data.sweepHome.toFixed(2) + '°' +
        (data.sweepLastReturnValid ? ' | last return error: ' + data.sweepLastReturnError.toFixed(2) + '°' : '')
      : 'fixed home: not set (first run will set it)';
    if (!data.positionFault && data.sweepPhase !== 'idle') {
      const pauseText = data.sweepPhase === 'measurement pause'
        ? ' | measure now: ' + (data.sweepPauseRemainingMs / 1000).toFixed(1) + ' s before return'
        : '';
      document.getElementById('sweepStatus').innerText =
        'sweep ' + data.sweepRepeatCurrent + ' / ' + data.sweepRepeatTotal + ' | ' + data.sweepPhase +
        ' | fixed home: ' + data.sweepStart.toFixed(2) + '° | turnaround: ' + data.sweepTarget.toFixed(2) + '°' +
        pauseText +
        (data.positionNotice ? ' | ' + data.positionNotice : '');
    } else if (document.getElementById('sweepStatus').innerText !== 'stopped') {
      document.getElementById('sweepStatus').innerText = data.sweepHomeSet
        ? 'ready | fixed home: ' + data.sweepHome.toFixed(2) + '°' +
          (data.sweepRepeatCompleted > 0 ? ' | completed: ' + data.sweepRepeatCompleted + ' / ' + data.sweepRepeatTotal : '') +
          (data.sweepLastReturnValid ? ' | last return error: ' + data.sweepLastReturnError.toFixed(2) + '°' : '')
        : 'ready | set a sweep home, or the first run will set it';
    }
  }).catch(() => {
    missed++;
    if (missed > 4) {
      document.getElementById('status').innerHTML = '<span class="disconnected">disconnected from ESP32 - motor will auto-stop</span>';
    }
  });
}
setInterval(poll, 300);
poll();
</script>
</body>
</html>
)HTML";
