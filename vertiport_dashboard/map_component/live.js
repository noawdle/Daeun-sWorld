/* Shared pure update path for live 2D/3D, also executed by fixture tests in Node. */
(function (root) {
  const finite = x => typeof x === 'number' && Number.isFinite(x);
  function interval(hz) { return 1000 / Math.max(1, Math.min(20, finite(hz) ? hz : 10)); }
  function project(point, transform) {
    const [x,y,z] = point.map((v,i) => v - transform.offset_m[i]);
    const a = transform.yaw_deg * Math.PI / 180;
    return [Math.cos(a)*x + Math.sin(a)*y, -Math.sin(a)*x + Math.cos(a)*y, z];
  }
  function disconnected(input, label='TELEMETRY STALE') {
    return {...input, position:null, path:[], twin:{...input.twin, expired:true,
      connection:label, objects:[], safety:'HOLD', attitude:null, fod:null}};
  }
  function update(input, scene, now=Date.now()) {
    const live=input.twin.live, tel=scene.drone || {}, age=now-Date.parse(tel.timestamp);
    if (tel.frame !== 'GAZEBO_WORLD_ENU' || !Number.isFinite(age) || age < -200 || age > live.stale_ms ||
        tel.ext?.valid !== true || tel.ext?.connected !== true ||
        (input.twin.mode === 'REAL' && tel.ext?.source !== 'real') || ![tel.x,tel.y,tel.z].every(finite)) {
      return disconnected(input, input.twin.mode==='REAL' ? 'REAL TELEMETRY DISCONNECTED / TELEMETRY STALE' : 'TELEMETRY STALE');
    }
    const stamp=Date.parse(tel.timestamp), previous=Date.parse(input.twin.timestamp);
    if (Number.isFinite(previous) && stamp < previous) return input; // out-of-order network response
    const position=project([tel.x,tel.y,tel.z],live.transform);
    const attitude=tel.attitude_convention==='ENU_FLU_RZYX_DEG' && [tel.roll,tel.pitch,tel.yaw].every(finite)
      ? [tel.roll,tel.pitch,tel.yaw-live.transform.yaw_deg] : null;
    const objects=scene.objects_valid && scene.frame==='GAZEBO_WORLD_ENU' ? (scene.objects||[])
      .filter(o => o.position_valid !== false && ['FOD','landing_pad','person','vehicle'].includes(o.class) && [o.x,o.y,o.z].every(finite))
      .map(o => { const [x,y,z]=project([o.x,o.y,o.z],live.transform); return {...o,x,y,z}; }) : [];
    const path=stamp===previous ? input.path : [...(input.path||[]),position].slice(-180);
    return {...input, position, path, twin:{...input.twin, expired:false, timestamp:tel.timestamp,
      valid_for_ms:Math.max(1,live.stale_ms-age), connection:'CONNECTED', attitude, objects,
      altitude:tel.altitude_m, flight_mode:tel.ext?.px4_mode||tel.flight_mode, armed:tel.armed,
      battery:tel.battery, safety:scene.safety?.decision||'HOLD', autoland:scene.autoland?.state,
      cameraStatus:scene.camera?.fresh ? 'FRESH' : 'STALE',
      fod:{count:(scene.fod||[]).length, confidence:Math.max(0,...(scene.fod||[]).map(o=>o.confidence||0)), analyzed_at:scene.timestamp}, fodExpired:!scene.objects_valid}};
  }
  const api={interval,project,update,disconnected};
  if (typeof module!=='undefined') module.exports=api;
  root.VertiportLive=api;
})(globalThis);
