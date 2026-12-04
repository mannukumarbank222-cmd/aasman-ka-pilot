// Pure flight physics, shared by game and tests
var PHYS = (function(){
  var D2R = Math.PI/180;
  var C = {
    RWY_LEN: 3200, RWY_HALF_W: 30, VR: 72, STALL: 62, CRUISE_ALT: 1100,
    MAX_SPD: 290, GLIDE: Math.tan(3*D2R)
  };
  // st: {x,y,z,spd,pitch,head,thr,onGround,phase,brake}
  // inp: {up,down,left,right,brake,auto}
  // dest runway: threshold at z = st.destZ (runway extends to destZ - RWY_LEN)
  function step(st, inp, dt){
    var ev = null;
    // throttle effect
    var target = st.thr * C.MAX_SPD;
    if (st.onGround){
      var acc = st.thr*7 - 0.6 - (inp.brake? 14:0) - (st.spd*0.004);
      st.spd = Math.max(0, st.spd + acc*dt);
      if (inp.up && st.spd > C.VR) st.pitch = Math.min(st.pitch + 6*dt, 10);
      else st.pitch = Math.max(0, st.pitch - 10*dt);
      if (inp.left) st.head += 4*D2R*dt*Math.min(1, st.spd/20);
      if (inp.right) st.head -= 4*D2R*dt*Math.min(1, st.spd/20);
      var vy = st.pitch>2 ? st.spd*Math.sin(st.pitch*D2R)*0.9 : 0;
      if (vy>0){ st.y += vy*dt; st.onGround=false; ev='liftoff'; }
      st.vy = vy;
    } else {
      // speed to target, gravity trades with pitch
      st.spd += (target - st.spd)*0.12*dt - Math.sin(st.pitch*D2R)*6*dt;
      st.spd = Math.max(20, st.spd);
      if (inp.auto){
        // autopilot: hold cruise altitude & steer to centerline
        var want = st.apAlt!==undefined? st.apAlt : C.CRUISE_ALT;
        var err = want - st.y;
        var dvy = Math.max(-25, Math.min(25, err*0.3));
        var tp = Math.max(-8, Math.min(10, Math.asin(Math.max(-0.9,Math.min(0.9,dvy/Math.max(st.spd,30))))/D2R));
        st.pitch += (tp - st.pitch)*2.5*dt;
        var hx = Math.max(-0.3, Math.min(0.3, st.x*0.002));
        st.head += (hx - st.head)*0.8*dt;
      } else {
        if (inp.up) st.pitch = Math.min(st.pitch + 9*dt, 20);
        else if (inp.down) st.pitch = Math.max(st.pitch - 9*dt, -15);
        else if (st.landAssist && st.y > 2){ var dzz=st.z-st.destZ, tp = dzz>0? -Math.atan2(st.y, dzz+500)/D2R : -1.5; tp=Math.max(-3.5,Math.min(-0.6,tp)); st.pitch += (tp - st.pitch)*1.2*dt; }
        else st.pitch += (0 - st.pitch)*0.15*dt;
        if (inp.left) st.head += 6*D2R*dt;
        if (inp.right) st.head -= 6*D2R*dt;
      }
      st.head = Math.max(-1.2, Math.min(1.2, st.head));
      var vy2 = st.spd*Math.sin(st.pitch*D2R);
      if (st.spd < C.STALL){ vy2 -= (C.STALL - st.spd)*0.6; ev='stall'; }
      if (st.y < 25 && st.assist){ if (st.pitch < -3) st.pitch = -3; if (vy2 < -4) vy2 = -4; }
      st.vy = vy2;
      st.y += vy2*dt;
      st.y = Math.min(st.y, 1500);
    }
    st.x += -Math.sin(st.head)*st.spd*dt;
    st.z += -Math.cos(st.head)*st.spd*dt;
    // ground contact in air
    if (!st.onGround && st.y <= 0){
      st.y = 0;
      var res = touchdown(st);
      ev = res;
    }
    return ev;
  }
  function onRunway(st){
    if (Math.abs(st.x) > C.RWY_HALF_W+25) return false;
    // origin runway: z from 0 to -RWY_LEN ; dest runway: destZ to destZ - RWY_LEN
    if (st.z <= 100 && st.z >= -C.RWY_LEN-100) return 'origin';
    if (st.z <= st.destZ + 400 && st.z >= st.destZ - C.RWY_LEN) return 'dest';
    return false;
  }
  function touchdown(st){
    var rw = onRunway(st);
    var hard = st.vy < -16;
    if (hard || st.pitch < -12 || st.spd > 190){
      st.onGround = true; st.crashed = true;
      st.crashWhy = hard ? 'बहुत तेज़ी से सीधे नीचे गिरे' : st.pitch < -12 ? 'नाक बहुत नीचे करके टकराए' : 'बहुत तेज़ रफ़्तार में उतरे';
      return 'crash';
    }
    st.onGround = true; st.pitch = 0;
    st.touchVy = st.vy;
    st.landedOn = rw || 'field';
    return 'touchdown';
  }
  function glideAlt(st){ // desired altitude for 3deg approach to dest threshold
    var dz = st.z - st.destZ; // positive before threshold
    return Math.max(0, dz*C.GLIDE);
  }
  return {C:C, step:step, glideAlt:glideAlt, onRunway:onRunway};
})();
if (typeof module!=='undefined') module.exports = PHYS;
