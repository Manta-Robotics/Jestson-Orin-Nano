import { advanceSurge, pilotForSpeed, surgeModel } from './uwb_surge_model.js';
import { RearFollowObserver, RearReversal, rearDemand } from './uwb_rear_follow.js';
import { UwbArcFollowControl } from './uwb_arc_follow.js';
import { frontTurnReference, minimumTurnThrottle, turnModelThrottle } from './uwb_turn_propulsion.js';
// Relative following uses UWB polar observations and IMU attitude. Optional
// GPS speed feedback supplements surge control; learned cruise thrust alone
// is NOT an absolute speed measurement.
import { UwbGpsSpeedLoop } from './uwb_gps_speed.js';
import {usableUwbPath} from './uwb_path_integration.js';
import { UwbRelativeNmpc } from './uwb_relative_nmpc.js';
const clamp=(x,a,b)=>Math.max(a,Math.min(b,x));
const wrap=x=>((x+180)%360+360)%360-180;

export function calibratedSideDemand(reference, positionError, speedLimit, closingLimit, distanceM, safetyDistanceM, deceleration) {
  const { pace, courseVelocity, courseErrorDeg, capturingSide } = reference;
  if (!pace) return null;
  const turnRate=reference.formationTurnRadS??0;
  const turnPace=clamp(turnRate * (reference.targetAcross??0),-0.12,0.12);
  const acceleration=clamp(0.27 * reference.alongAcceleration,-0.09,0.09);
  if (!capturingSide && pace.leadMps < 0.10 && acceleration <= 0.025
    && Math.abs(positionError.x) < 0.8) {
    return { heading: courseErrorDeg, demand: 0, throttle: 0 };
  }
  const correction=clamp(0.44 * positionError.x+0.14 * courseVelocity.x,-0.30,Math.min(0.28,closingLimit));
  const advance=clamp(pace.leadMps+turnPace+acceleration+correction,0,speedLimit);
  const lateral=clamp(0.48 * positionError.y+0.20 * courseVelocity.y-turnRate * (reference.targetAlong??0),-0.36,0.36);
  const turnLimit=capturingSide?38:24;
  const offset=clamp(Math.atan2(lateral,Math.max(advance,0.18))*180/Math.PI,-turnLimit,turnLimit);
  const direction=offset*Math.PI/180;
  const heading=wrap(courseErrorDeg+offset);
  const alignment=Math.max(0.20,Math.cos(heading*Math.PI/180));
  let approachSpeedLimit=speedLimit;
  const position=reference.relativeBodyM;
  const velocity=reference.relativeVelocityBodyMps;
  const predictedRange=Math.hypot(position.x,position.y);
  const forwardComponent=position.x/Math.max(0.1,predictedRange);
  if(forwardComponent>0.08){
    const sideComponent=position.y/Math.max(0.1,predictedRange);
    const floor=Math.max(safetyDistanceM+reference.uncertaintyM,0.80*reference.distanceM);
    const room=Math.max(0,Math.min(distanceM,predictedRange)-floor);
    const reaction=0.75*deceleration;
    const allowedClosing=Math.sqrt(reaction**2+2*deceleration*room)-reaction;
    const targetRadial=(velocity.x+pace.ownMps)*forwardComponent
      +(velocity.y+pace.ownLateralMps)*sideComponent;
    approachSpeedLimit=clamp((targetRadial+allowedClosing)/forwardComponent,0,speedLimit);
  }
  const demand=clamp((advance*Math.cos(direction)+lateral*Math.sin(direction))*alignment,0,approachSpeedLimit);
  const corrected=clamp(demand+0.22*(demand-pace.ownMps),0,approachSpeedLimit);
  const throttle=demand<0.045?0:pace.commandDeadband+corrected/pace.speedPerPercent;
  return { heading, demand, throttle };
}

// Add a body-bearing constraint to the original relative-motion follower.
// All velocities here are UWB-relative; learned thrust is only a nominal
// lookahead for steering, never a measurement of either vessel's speed.
function currentDemand(reference,distanceM,trackHeading,throttleLimit,yawRateDegS,maxYawRateDegS) {
  const [radial,along,velGain,drag,turnGain,rateDamp,leadMix,waterAim,shift,cut,anticipation,headingTau] = [0.7757, 0.5417, 0.2357, 1.1001, 0.7461, 0.1765, 0.648, 0.3636, 0.2301, 0.3584, 0.3974, 0.3599];
  const kv=13,turnFloor=29,avoid=.7,settle=.11,limit=15;
  const p=reference.relativeBodyM,v=reference.relativeVelocityBodyMps;
  const side=Math.sign(reference.bearingDeg),d=reference.distanceM;
  const own=clamp(reference.zoneSurgeMps,0,2.1);
  const yaw=yawRateDegS*Math.PI/180;
  const hx=p.x/distanceM,hy=p.y/distanceM;
  const closing=-(hx*v.x+hy*v.y);
  const relX=own+v.x,relY=v.y-clamp(.38*own*yaw,-.26,.26);
  const vx=relX+leadMix*((reference.zoneLead?.x??relX)-relX);
  const vy=relY+leadMix*((reference.zoneLead?.y??relY)-relY);
  const speed=Math.hypot(vx,vy);
  const course=reference.courseErrorDeg*Math.PI/180;
  const courseDiff=wrap(Math.atan2(vy,vx)*57.296-reference.courseErrorDeg);
  const omega=clamp(reference.formationTurnRadS??0,-.32,.32);
  const aim=course+clamp(courseDiff,-48,48)*.017453*clamp((speed-.18)/.54,0,1)*waterAim;
  const c=Math.cos(aim),s=Math.sin(aim);
  const error=distanceM-d;
  const a=p.x*c+p.y*s, b=side*(p.y*c-p.x*s);
  const moving=clamp((speed-.25)/.46,0,1);
  const lateral=side*(v.y*c-v.x*s);
  const relative=v.x*c+v.y*s;
  const offset=shift*Math.min(1.2,speed);
  const advance=clamp((a-offset)*along,-.75,1.4)+clamp(relative*velGain,-.28,.32);
  const transfer=clamp((b-d)*radial+clamp(lateral*velGain,-.30,.32),-.87,1.28);
  const turning=clamp(anticipation*omega,-.22,.22)*moving;
  const slotX=advance*c - side*s*transfer;
  const slotY=advance*s + side*c*transfer;
  const weight=(.74+.26*moving)*clamp((b+.12)/.59,0,1);
  const correction=clamp(error*radial-clamp(closing*velGain,-.37,.37),-.8,1.3);
  let tx=vx+weight*slotX+(1-weight)*hx*correction+.10*clamp((own-.9)/.6,0,1)+turning*(side*d*c-vy);
  let ty=vy+weight*slotY+(1-weight)*hy*correction+turning*(side*d*s+vx);
  // Avoid a hard turn across the leader's track when slowing down ahead.
  const movingLead=clamp((speed-.20)/.34,0,1);
  const alongDemand=tx*c+ty*s, crossDemand=ty*c-tx*s;
  if (alongDemand<cut*speed && b>.18 && a<.1) {
    const follow=clamp((.1-a)/.68,0,1)*movingLead;
    const goal=Math.max(0,alongDemand)+(Math.max(0,cut*speed-alongDemand)*.35);
    const sideDemand=clamp(crossDemand,-.48*speed,.48*speed);
    tx+=follow*(goal*c-sideDemand*s-tx);
    ty+=follow*(goal*s+sideDemand*c-ty);
  }
  const futureX=p.x+.85*v.x, futureY=p.y+.85*v.y;
  const risk=clamp((avoid+.32-Math.abs(futureY))/.41,0,1)*clamp((3.15-distanceM)/1.4,0,1)*clamp((hx-.28)/.52,0,1);
  ty-=side*risk*.49;
  const catchup=clamp((p.x-.3)/1.55,0,1)*clamp((speed-.55)/.48,0,1)*clamp((.79-closing)/.6,0,1);
  const speedGoal=clamp(Math.hypot(tx,ty)+.42*catchup,0,1.96);
  let heading=wrap(Math.atan2(ty,tx)*57.296);
  const angular=wrap(Math.atan2(p.y,p.x)*57.296);
  if(distanceM>1.55){
    const intercept=wrap(angular-side*Math.asin(clamp((d+.05)/distanceM,0,1))*57.296);
    heading=wrap(heading+clamp((distanceM-1.55)/1.3,0,.85)*clamp(wrap(intercept-heading),-65,65));
  }
  // As speed increases, blend toward the leader's course with a bounded
  // lateral correction. Avoid chasing the old slot while rounding a bend.
  const fast = clamp((speed-1.1)/.3,0,1);
  const leadAngle = wrap(Math.atan2(vy,vx)*180/Math.PI);
  const preview = clamp(courseDiff,-18,18);
  // When lagging, the course estimate already contains the turn. Avoid
  // steering back across the track to correct the full offset at once.
  const lag = clamp((a-.65)/1.2,0,1);
  const lateralTrim = side*clamp((b-d)*16+5*lateral,-12,12)*(1-0.75*lag);
  const parallelAim = wrap(leadAngle + lateralTrim + 0.6*preview);
  const nearBeam = clamp((b+0.6)/1.1,0,1)*clamp((6.6-distanceM)/2,0,1);
  heading=wrap(heading+fast*nearBeam*clamp(wrap(parallelAim-heading),-48,48));
  if (Math.abs(heading)>135 && Math.abs(yawRateDegS)>10)heading=Math.sign(yawRateDegS)*149;
  // Respect the vessel's yaw-rate setpoint before converting it to differential thrust.
  const rateLimit = Math.min(46, maxYawRateDegS);
  const unwind=clamp((Math.abs(yawRateDegS)-4)/10,0,1);
  const speedDamping=Number.isFinite(reference.fittedSurge)
    ? .18*clamp((reference.fittedSurge-.35)/.55,0,1)*clamp((14-Math.abs(heading))/9,0,1) : 0;
  const targetRate=clamp(turnGain*wrap(heading-(headingTau+.38*unwind+speedDamping)*yawRateDegS),-rateLimit,rateLimit);
  const torque=(.102+.17*own)*targetRate+rateDamp*(targetRate-yawRateDegS);
  let steer=clamp(torque+3.5*clamp(torque/1.8,-1,1),-limit,limit);
  const surge=clamp(speedGoal*(1-.72*clamp((Math.abs(heading)-19)/85,0,1)),0,1.95);
  let power=clamp(8+drag*(21*surge+10*surge*surge)+kv*(surge-own),0,throttleLimit);
  // Only correct thrust for measured longitudinal motion. Do not let the
  // new absolute speed scale alter the kinematic course and yaw controller.
  const fitted=reference.fittedSurge;
  if(Number.isFinite(fitted) && fitted>.25 && Math.abs(heading)<24 && b>.5 && a>.25 && relative>-.15) {
    const pace=pilotForSpeed(fitted+clamp(.32*(a-.12)+.48*relative,-.20,.25));
    const blend=clamp((32-Math.abs(heading))/20,0,1)*clamp((.2-closing)/.2,0,1);
    power+=blend*clamp(pace-power,0,6);
  }
  if(catchup>.3 && Math.abs(heading)<22)power+=catchup*(throttleLimit-power);
  // Reduce common thrust while rounding the outside of a slow bend.
  const offBow=clamp((Math.abs(angular)-28)/34,0,1);
  const slowTurn=clamp((1.5-speed)/.42,0,1)*offBow*clamp((Math.abs(heading)-8)/18,0,1);
  const turnPower=clamp(8+20*speed+9*speed*speed,18,throttleLimit);
  power-=slowTurn*Math.max(0,power-turnPower);
  // At high thrust sub-deadband steering only consumes motor headroom.
  const straight=clamp((power-68)/15,0,1)*clamp((7-Math.abs(heading))/5,0,1)
    *clamp((7-Math.abs(yawRateDegS))/5,0,1);
  steer*=1-straight*clamp((4.1-Math.abs(steer))/1.1,0,1);
  if (b>.25 && a<-.18 && relative<-.08) power*=1-.77*clamp((-a-.18)/.57,0,1);
  if(Math.abs(heading)>16)power=Math.max(power,Math.abs(steer)/.45);
  if(Math.abs(heading)>65 && speedGoal>.40)power=clamp(turnFloor,Math.abs(steer)/.45,throttleLimit);
  // Low through-water speed makes course from a single fix unreliable.
  // Hold the beam within a range while matching longitudinal translation.
  const [vCut,end,room,dead,radialK,lateralK,windup,turnCap,damp,step,boost,trim] = [0.4054, 0.9171, 1.35, 0.23, 45.2868, 32.6333, 0.1846, 10, 0.1321, 0.49, 1.2, 0.1947];
  const settled=clamp((end-speed)/(end-vCut),0,1)*clamp((room-distanceM)/.38,0,1)
    *clamp((side*hy-.22)/.47,0,1)*clamp((1.28-own)/.62,0,1);
  if(settled>0){
    const sideError=side*p.y-d;
    const rateAcross=side*(v.y-.27*own*yaw);
    const projected=sideError+clamp(rateAcross,-.6,.6)*.64;
    const offset=Math.sign(projected)*Math.max(0,Math.abs(projected)-dead);
    const trimAngle=clamp(wrap(reference.courseErrorDeg),-39,39)*.36;
    const diff=clamp(side*(radialK*offset+lateralK*rateAcross)+trimAngle,-34,34);
    const turn=windup*diff-damp*yawRateDegS;
    const gentle=clamp(turn+3.4*clamp(turn/1.3,-1,1),-turnCap,turnCap);
    const speedThrough=clamp(vx+step*(p.x-trim)+.15*v.x,.01,1.1);
    const level=boost*(8+23*speedThrough+9*speedThrough*speedThrough)+10*(speedThrough-own);
    let drive=clamp(level,0,throttleLimit);
    if(p.x<-.25&&v.x<-.08)drive*=clamp(1.0+1.3*(p.x+.25),0,1);
    if (projected<-.24 && rateAcross<-.04)drive=Math.min(drive,Math.max(10,Math.abs(gentle)/.45));
    if (!power)drive=0;
    steer+=settled*(gentle-steer);
    power+=settled*(drive-power);
  }
  // Match the leader within the selected side sector. Reserve room to
  // change speed before the target crosses the forward or aft boundary.
  const pace = reference.beamPaceMps;
  if (Number.isFinite(pace) && !reference.capturingSide && power > 0) {
    const across = side * p.y;
    const halfAngle = reference.angleToleranceDeg * Math.PI / 180;
    const room = Math.min(Math.max(0, across) * Math.tan(halfAngle), d * Math.sin(halfAngle));
    const ahead = p.x + .6 * clamp(pace - own + yaw * p.y, -.7, .7);
    const error = ahead - clamp(ahead, -.4 * room, .4 * room);
    const match = clamp(pace + .53 * error + side * omega * d * .85, 0, 1.99);
    // Outside parallel cruise the existing turn and reacquisition laws apply.
    const weight = clamp((across - .32*d) / (.32*d), 0, 1) * clamp((1.72*d - distanceM) / (.28*d), 0, 1)
      * clamp((pace - .38) / .36, 0, 1) * clamp((1.39 - pace) / .2, 0, 1)
      * clamp((42 - Math.abs(reference.courseErrorDeg)) / 17, 0, 1);
    const projected = across + .4 * clamp(side * v.y, -.4, .4);
    const desired = wrap(reference.courseErrorDeg + .65 * omega * 180 / Math.PI
      + side * clamp((projected - d - .08) * 12, -14, 10));
    const yawGoal = clamp(.85 * desired - .38 * yawRateDegS + omega * 180 / Math.PI, -rateLimit, rateLimit);
    const moment = (.102 + .17 * own) * yawGoal + .18 * (yawGoal - yawRateDegS);
    const helm = clamp(moment + 3.5 * clamp(moment / 1.6, -1, 1), -limit, limit);
    steer += weight * (helm - steer);
    power += weight * (clamp(8 + 21 * match + 10 * match * match, 0, throttleLimit) - power);
  }
  // Reduce surge as the leader slows down abeam.
  const passing=clamp((.86-speed)/.56,0,1)*clamp((Math.abs(angular)-45)/25,0,1);
  if (passing>0 && distanceM>d) power-=passing*Math.max(0,power-(8+21*speed+10*speed*speed));
  if (distanceM<1.7 && Math.abs(heading)>95 && closing>-.2) power=0;
  if((speedGoal<settle && error<.2) || (speed<.17 && error<.2 && closing>-.04)
      ||(hx>.45 && (closing>.18+.58*error || (Math.hypot(futureX,futureY)<.75 && closing>.12))))power=0;
  if(hx>.75 && closing>.36 && error<1.4 && power>0)power=Math.min(power,Math.max(Math.abs(steer)/.45,26+26*error-16*closing));
  if (hx>.55 && error<2.2 && closing>.34 && Math.hypot(futureX,futureY)<1.02) power=0;
  if (distanceM<1.85 && Math.abs(heading)>58 && closing>.03) power=0;
  // A lead turning across the inside beam can consume the separation
  // before the forward-only closing test becomes active.
  if(side*hy>.55 && distanceM<d && closing>.12 && distanceM-1.1*closing<.7*d)power=0;
  if(!power)steer=0;
  return {heading:trackHeading,active:1,floor:0,boost:2,brake:.08,limit,turnAway:false,oneProp:Math.abs(heading)>26,throttle:clamp(power,0,throttleLimit),steer,mixture:1};
}

function zoneDemand(reference, distanceM, rangeRate, trackHeading, throttleLimit, actuator, yawRateDegS, maxYawRateDegS) {
  if(reference.distanceM<=1.2 && reference.allowFarCatchup)
    return currentDemand(reference, distanceM, trackHeading, throttleLimit, yawRateDegS, maxYawRateDegS);

  const [space,courseWeight,closing,look,turnGain,boost,brake,limit,motion,center,pace,approach] = [0.317,1.006,0.407,0.77,0.611,2.463,0.073,13.947,0.621,0.619,11.455,0.647];
  const p=reference.relativeBodyM, v=reference.relativeVelocityBodyMps;
  const side=Math.sign(reference.bearingDeg), d=reference.distanceM;
  const bearing=side*Math.atan2(p.y,p.x)*180/Math.PI;
  const course=reference.courseErrorDeg*Math.PI/180;
  const yawRate=yawRateDegS*Math.PI/180;
  const own=reference.zoneSurgeMps;
  const ownSpeed=clamp(own,0,2.0);
  const targetForward=reference.zoneLead?.x ?? ownSpeed+v.x;
  const targetAcross=reference.zoneLead?.y ?? v.y-clamp(yawRate*ownSpeed*0.46,-.24,.24);
  const lead=clamp(Math.hypot(targetForward,targetAcross),0,2.3);
  const gap=distanceM-d;
  const scale=clamp(d/2,.5,1);
  const active = reference.allowFarCatchup ?
    Math.max(clamp((lead-.39)/.42,0,1),clamp((Math.abs(gap)-.13)/.34,0,1),clamp((Math.abs(90-bearing)-17)/20,0,1)) : 0;
  if(!active)return {heading:trackHeading,floor:0,active,boost,brake,limit,throttle:0,mixture:0};
  const dt=.15, horizon=Math.round(look/dt);
  const trueCourse=Math.atan2(targetAcross,targetForward);
  const courseDelta=wrap((trueCourse-course)*180/Math.PI)*Math.PI/180;
  const prediction=clamp(courseDelta,-.85,.85)*clamp((lead-.22)/.52,0,1);
  const aim=course+prediction*approach;
  const turnRate=clamp(reference.formationTurnRadS??0,-.30,.30)*turnGain;
  const rateNow=side*yawRateDegS;
  const applied=side*actuator.steering;
  const turningPower=Math.sign(applied)*Math.max(0,Math.abs(applied)-3.48);
  const predictedRate=rateNow+.22*clamp(8.32*turningPower-(.96+1.58*ownSpeed)*rateNow,-48,48);
  const rawTurn=clamp(side*(reference.formationTurnRadS??0),-.32,.32);
  const inward=clamp((-rawTurn-.08)/.14,0,1)*clamp((lead-.38)/.52,0,1);
  const inside=inward*clamp((2.1*d-distanceM)/(.80*d),0,1);
  const h=wrap(side*aim*180/Math.PI + look*(.40*side*turnRate*57.3 - .42*predictedRate)+inside*rawTurn*57.3*(0.45));
  const c=Math.cos(aim),s=Math.sin(aim);
  const along=p.x*c+p.y*s;
  const cross=side*(p.y*c-p.x*s)+.19*look*side*(v.y*c-v.x*s);
  const turn=side*turnRate;
  const yaw=rateNow+.75*(predictedRate-rateNow);
  const tx=targetForward, ty=side*targetAcross;
  const diff=Math.sign(along)*Math.max(0,Math.abs(along)-.20);
  const longitudinal=clamp(diff,-1.4,2.5);
  const hullTurn=clamp(turn*d,-.32,.52);
  const surgeGoal=clamp(lead+hullTurn+space*longitudinal,0,1.95);
  const lateral=clamp(Math.atan2((cross-d)*courseWeight+closing*rangeRate,Math.max(.75,lead))*57.3,-26,22);
  const intercept=clamp(bearing-48,-85,80);
  const closingSpeed=-(p.x*v.x+p.y*v.y)/Math.max(.2,distanceM);
  const restrict=clamp((1.31-lead)/.62,0,1)*clamp((gap-.28)/.88,0,1);
  const catchup=clamp((gap-.4)/1.15,0,1)*clamp((.72-closingSpeed)/.68,0,1)*(1-restrict*.60);
  const error=clamp(h+lateral,-90,90);
  const away=clamp((40-bearing)/35,0,1);
  const heading=error+catchup*(intercept-error);
  const fast=clamp((lead-1.04)/.32,0,1);
  const settle=fast*clamp((1.26-gap)/.54,0,1)*clamp((bearing-18)/28,0,1);
  const bank=clamp(h+(cross-d-(0.273)*scale)*14+9*rangeRate,-44,22);
  const direction=heading+settle*(Math.min(heading,bank)-heading)-(12.827)*inside*clamp((64-bearing)/28,0,1);
  const rateLimit = Math.min(32, maxYawRateDegS);
  const demand=clamp(direction*center+turn*45+inside*rawTurn*(4.376),-rateLimit,rateLimit);
  const targetRate=demand*Math.PI/180;
  const gain=.115+.16*ownSpeed;
  const torque=gain*demand+(brake+.08*settle)*(demand-yaw);
  let steer=clamp(torque+3.5*clamp(torque/1.45,-1,1),-limit,limit);
  const speed=clamp(surgeGoal+catchup*(1.62-surgeGoal),0,1.95)*clamp(1-motion*Math.max(0,Math.abs(heading)-16)/70,.27,1);
  const drag=13*speed+18*speed*speed+boost*Math.abs(targetRate)*(speed+.1)+inside*(5.708);
  let throttle=clamp(8+drag+pace*(speed-ownSpeed),0,throttleLimit);
  if(Math.abs(heading)>19)throttle=Math.min(throttleLimit,Math.max(throttle,Math.abs(steer)/.36));
  if(lead<.24 && gap<.3*scale && ownSpeed<.45) throttle=0;
  const tangent=clamp(Math.asin(clamp((d+.08)/distanceM,0,1))*57.3,32,83);
  const slow=clamp((.54-lead)/.30,0,1)*clamp((gap-.20)/.50,0,1);
  if(slow>0 && bearing>15){
    const angle=bearing-tangent;
    const capture=clamp(.54*angle-.15*yaw+4,-9.5,14);
    const drive=clamp(36+11*clamp(gap-.5,0,1)-.16*angle,Math.abs(capture)/.36,throttleLimit);
    throttle+=slow*(drive-throttle);
    steer+=slow*(capture-steer);
  }
  if(restrict>0) {
    const coastPace = clamp(lead+.33*clamp(along-.25,-1.1,1.2)-.25*closingSpeed,.34,1.4);
    const cap=clamp(8+14*coastPace+18*coastPace*coastPace,Math.abs(steer)/.36,throttleLimit);
    throttle+=restrict*(Math.min(cap,throttle)-throttle);
  }
  const curving=clamp((-h-10)/24,0,1);
  const overshoot=clamp((closingSpeed-.46)/.42,0,1)*clamp((1.9*d-distanceM)/(.55*d),0,1);
  const nowTurn=Math.max(clamp((20-bearing)/35,0,1),
    curving*clamp((closingSpeed-.1)/.41,0,1),overshoot*clamp((90-bearing)/40,0,1));
  if(nowTurn>0){
    steer+=nowTurn*(-14-steer);
    throttle+=nowTurn*(Math.min(throttleLimit,43)-throttle);
  }
  if(inside>.05 && gap<.9 && lead>.8){
    const damp=clamp((distanceM-.74*d)/(.25*d),0,1);
    const demand=clamp((-13.377)+.47*(h-(60-bearing)*.35)-.16*yaw,-16,0);
    steer+=inside*(Math.min(steer,demand)-steer);
    throttle+=inside*damp*(Math.min(throttleLimit,Math.max(throttle,Math.abs(steer)/.36+5))-throttle);
  }
  const insideRate = -side*(reference.formationTurnRadS ?? 0);
  const dtTurn=actuator.curveAt==null ? .10 : clamp((actuator.at-actuator.curveAt)/1000,0,.25);
  actuator.curveAt=actuator.at;
  actuator.curveAmount=clamp((actuator.curveAmount??0)+dtTurn*(insideRate-.026),0,2.45);
  if (insideRate < .025) actuator.curveAmount*=Math.exp(-dtTurn/1.15);
  if(actuator.curveAmount>1.02 && insideRate>.13) actuator.lastCorner=actuator.at;
  if(actuator.at-actuator.lastCorner<6100 && lead<.70 && gap<1.21*scale && bearing>18 && bearing<105 && ownSpeed<1.15) {
    if(ownSpeed<.25)actuator.pausedAt=actuator.at;
    return {heading:trackHeading,floor:0,active:1,boost:0,brake:0,limit,throttle:0,turnAway:false,steer:0,mixture:1};
  }
  if(insideRate>.085 && actuator.curveAmount>.74 && gap<.55*scale && lead<2 && (gap<.13 || closingSpeed>-.34) && bearing>3 && bearing<123) {
    actuator.coastUntil=actuator.at+4000;
  }
  if(actuator.coastUntil>actuator.at && insideRate>.08 && lead<.75) actuator.coastUntil=actuator.at+2850;
  // Turn toward the lead's outgoing course. Keep the chosen direction while
  // crossing the bearing wrap at the stern to avoid reversing a running turn.
  if(ownSpeed<.11 && lead<.27 && gap<.63*scale && bearing>30 && bearing<132)actuator.slowAt=actuator.at;
  if(actuator.slowAt && actuator.at-actuator.slowAt<1600 && lead<.43 && bearing>28 && bearing<135 && gap<.73*scale){
    return {heading:trackHeading,floor:0,active:1,boost:0,brake:0,limit,throttle:0,turnAway:false,steer:0,mixture:1};
  }
  // A short low-speed reversal should not drive a U-turn across the leader's path.
  if (lead<.28 && ownSpeed<.32 && gap<.92*scale) actuator.pausedAt=actuator.at;
  if (actuator.at-actuator.pausedAt<6900 && lead<.5 && gap<1.72*scale && bearing>18 && bearing<149){
    return {heading:trackHeading,floor:0,active:1,boost:0,brake:0,limit,throttle:0,turnAway:false,steer:0,mixture:1};
  }
  const reversing=tx<-.28 && Math.abs(bearing)>55 && (closingSpeed<.13 || gap>.40);
  const flankPivot=actuator.flankPivotUntil>actuator.at && (bearing<-36 || bearing>110);
  if(flankPivot && gap>-.35*scale && bearing<-36) {
    actuator.recoverSign=-1;
    actuator.sternUntil=actuator.at+3600;
  }
  if(bearing>=-42 && bearing<78)actuator.flankPivotUntil=-Infinity;
  const behind=Math.abs(bearing)>117 || reversing;
  if(!behind && Math.abs(bearing)<45 && bearing>-13)actuator.recoverSign=0;
  if(behind && (!actuator.recoverSign || !(actuator.sternUntil>actuator.at)) && gap>-.47*scale){
    const movingAway=lead>.49 && targetForward<-.18;
    const angle=wrap(Math.atan2(ty,tx)*57.3-.62*yaw);
    actuator.recoverSign=Math.abs(yaw)>11 ? Math.sign(yaw) : movingAway && Math.abs(angle)>57 ? Math.sign(angle) :
      Math.abs(yaw)>9 && Math.abs(bearing)>139 ? Math.sign(yaw) : Math.sign(bearing);
  }
  if(behind && actuator.recoverSign)actuator.sternUntil=actuator.at+3700;
  if(insideRate<-.065 || (gap>.35 && lead>.92 && closingSpeed<-.28 && actuator.curveAmount>2.15))actuator.coastUntil=null;
  const rotating=actuator.sternUntil>actuator.at && actuator.recoverSign && (bearing< -40 || bearing>75 || reversing);
  if(rotating && gap>-.48*scale) {
    const sign=actuator.recoverSign;
    const turn=sign*(flankPivot?16.45:15.8);
    const drive=Math.min(throttleLimit,Math.abs(turn)/.45);
    return {heading:trackHeading,floor:0,active:1,boost:0,brake:0,limit,oneProp:true,throttle:drive,turnAway:turn<0,steer:side*turn,mixture:1};
  }
  if(actuator.coastUntil>actuator.at && gap<.93*scale && bearing>-31) {
    const turning=insideRate>.075 && bearing<78 && lead>.22 && gap>-.44*scale;
    const pivot=turning ? clamp(7.1+(51-bearing)*.035+.074*(yaw+20),6.85,9.25) : 0;
    return {heading:trackHeading,floor:0,active:1,boost:0,brake:0,limit,oneProp:true,throttle:pivot/.45,turnAway:true,steer:-side*pivot,mixture:1};
  }
  if(bearing<28 && gap<1.2 && gap>-.76*scale && lead>.31 && bearing>-118 && (targetAcross*side<-.20 || h<-26)) {
    const pivot=clamp(15.5+.15*(yaw+27),11.8,16.5);
    return {heading:trackHeading,floor:0,active:1,boost:0,brake:0,limit,oneProp:true,throttle:Math.min(throttleLimit,pivot/.45),turnAway:true,steer:-side*pivot,mixture:1};
  }
  if(insideRate>.126 && lead>1.08 && gap<1.2 && bearing<61 && distanceM>.925*d && h<-18 && yaw>-19) {
    const ramp=clamp((-h-18)/13,0,1)*clamp((61-bearing)/15,0,1);
    steer+=ramp*(-16.4-steer);
    throttle+=ramp*(Math.min(throttleLimit,45)-throttle);
  }
  if(gap>1.18*scale){
    const strength=clamp((gap-1.18*scale)/(1.64*scale),0,1);
    const desiredBearing=clamp(Math.asin(clamp((d+.3)/distanceM,0,1))*57.3,12,55);
    const facing=bearing< -145 && actuator.recoverSign>0 ? bearing+360 : bearing;
    const delta=facing-desiredBearing;
    const toGoal=Math.atan2(side*p.y-d*c,p.x+side*d*s);
    const angleAcross=clamp((ty*Math.cos(toGoal)-tx*Math.sin(toGoal))/1.88,-.73,.73);
    const predicted=wrap((toGoal+Math.asin(angleAcross)*.75)*57.3);
    const advance=.35*clamp((gap-1.45)/1.54,0,1)*clamp((lead-.45)/.45,0,1)*clamp((100-Math.abs(bearing))/45,0,1);
    const corrected=delta+advance*clamp(wrap(predicted-delta),-31,34);
    const rotation=clamp(.83*corrected,-34,34);
    const moment=rotation*(.12+.17*ownSpeed)+.092*(rotation-yaw);
    const rudder=clamp(moment+3.5*clamp(moment/1.24,-1,1),-15.5,15.5);
    const drive=clamp(90-1.18*Math.max(0,Math.abs(corrected)-21)-24*clamp(closingSpeed-.6,0,1),Math.abs(rudder)/.36+1,throttleLimit);
    steer+=strength*(rudder-steer);
    throttle+=strength*(drive-throttle);
  }
  return {heading:trackHeading,floor:0,active,boost:0,brake:0,limit,throttle,turnAway:steer<-5&&(heading<-12||nowTurn>.3),steer:side*steer,mixture:active};
}

function bodyBearingConstraint(reference, config, distanceM, cruise, deceleration, rangeRate, actuator, yawRateDegS) {
  const angle = reference.bearingDeg * Math.PI / 180;
  const position = reference.relativeBodyM;
  const velocity = reference.relativeVelocityBodyMps;
  const coursePosition = reference.coursePosition ?? position;
  const courseVelocity = reference.courseVelocity ?? velocity;
  const courseError = reference.courseErrorDeg ?? 0;
  const inertialFormation = Number.isFinite(reference.alongAcceleration);
  const positionError = {
    x: coursePosition.x - (reference.targetAlong ?? reference.distanceM * Math.cos(angle)),
    y: coursePosition.y - (reference.targetAcross ?? reference.distanceM * Math.sin(angle)),
  };
  const bearing = Math.atan2(position.y, position.x) * 180 / Math.PI;
  const bearingError = wrap(bearing - reference.bearingDeg);
  const side = Math.sign(reference.bearingDeg);
  const gain = reference.positionGain;
  const driveSpeedLimit = Math.min(config.maxSpeedMps,
    config.commissioningMode ? config.commissioningSpeedMps : config.maxSpeedMps);
  const nominalSideLimit = Math.min(reference.maxSpeedMps, driveSpeedLimit);
  // Use the measured line to the side slot while catching up. At long range
  // it is less sensitive to errors in the estimated leader course.
  const slotAngle = angle + courseError * Math.PI / 180;
  const slotForward = position.x - reference.distanceM * Math.cos(slotAngle);
  const slotRight = position.y - reference.distanceM * Math.sin(slotAngle);
  const chaseHeading = Math.atan2(slotRight, slotForward) * 180 / Math.PI;
  const catchup = reference.allowFarCatchup && position.x > 0
    ? Math.min(
      clamp((distanceM - reference.distanceM - 0.7) / 2.0, 0, 1),
      clamp((slotForward - 0.65) / 2.0, 0, 1),
      clamp((75 - Math.abs(chaseHeading)) / 30, 0, 1),
    )
    : 0;
  const throttlePerMps = config.relativeThrottleLimitPercent / config.maxSpeedMps;
  const nominalThrottleLimit = nominalSideLimit * throttlePerMps;
  // Let heading guidance blend back sooner than the throttle ceiling. A fast
  // leader still needs substantial drive when the longitudinal error is small.
  const approachAuthority = reference.allowFarCatchup && position.x > 0
    ? Math.min(
      clamp((slotForward - 0.15) / 0.85, 0, 1),
      clamp((distanceM - 0.85 * reference.distanceM) / 0.65, 0, 1),
      clamp((85 - Math.abs(chaseHeading)) / 30, 0, 1),
    )
    : 0;
  const matchAuthority = reference.allowFarCatchup && Math.abs(courseError) < 55
    ? clamp((cruise - nominalThrottleLimit) / 18, 0, 1)
    : 0;
  const rising = reference.useZone && reference.allowFarCatchup && position.x > 0
    ? clamp((position.x - 0.35) / 0.95, 0, 1) * clamp((distanceM/reference.distanceM - 0.74) / 0.23, 0, 1)
    : 0;
  const paceAuthority = reference.useZone && reference.allowFarCatchup && reference.zoneLead && Math.abs(courseError)<45
    ? clamp((Math.hypot(reference.zoneLead.x,reference.zoneLead.y)-.62)/.55,0,reference.distanceM<=1.2 && !reference.pace ? 1 : .82)
      *clamp((distanceM/reference.distanceM-.78)/.16,0,1)*clamp((position.x+.6)/.53,0,1) : 0;
  const authority = Math.max(catchup, approachAuthority, matchAuthority, rising, paceAuthority);
  const throttleLimit = nominalThrottleLimit
    + authority * (driveSpeedLimit * throttlePerMps - nominalThrottleLimit);
  const speedLimit = throttlePerMps > 0 ? throttleLimit / throttlePerMps : nominalSideLimit;
  const steeringLookahead = Math.max(0.35, cruise / throttlePerMps + Math.max(0, velocity.x));
  const lateralCorrection = gain * positionError.y + 0.45 * courseVelocity.y;
  const correctionLimit = reference.capturingSide ? 38 : 24;
  const lateralHeading = clamp(Math.atan2(lateralCorrection, steeringLookahead) * 180 / Math.PI,
    -correctionLimit, correctionLimit);
  const clearance = Math.max(0, distanceM - config.safetyDistanceM - reference.uncertaintyM);
  const rangeLimit = Math.sqrt(2 * deceleration * clearance);
  const calibrated=calibratedSideDemand(reference,positionError,speedLimit,rangeLimit,distanceM,config.safetyDistanceM,deceleration);
  const sideHeading = wrap(courseError+lateralHeading);
  const trackHeading = calibrated?.heading ?? wrap(sideHeading + catchup * wrap(chaseHeading - sideHeading));
  const zone=reference.useZone ? zoneDemand(reference,distanceM,rangeRate,trackHeading,throttleLimit,actuator,yawRateDegS,config.maxYawRateDegS) : null;
  const bow = 0;
  const sectorHeading = zone?.heading ?? trackHeading;
  const coverageDeg = reference.coverageDeg ?? 90;
  // A partial-coverage receiver needs the bow to turn before losing the tag.
  const edgeError = side * bearing - (coverageDeg - 9);
  const heading = coverageDeg < 180 && edgeError > 0
    ? side * Math.max(side * trackHeading, clamp(1.35 * edgeError, 0, 25))
    : sectorHeading;
  const courseAlignment = Math.max(0, Math.cos(courseError * Math.PI / 180));
  const alongError = positionError.x + catchup * (slotForward - positionError.x);
  const closing = clamp(0.8 * gain * alongError, -config.maxReverseSpeedMps,
    Math.min(inertialFormation ? 0.30 + 0.20 * catchup : 0.45, speedLimit, rangeLimit));
  const turnPace = reference.useZone ? 0
    : clamp((reference.formationTurnRadS ?? 0) * (reference.targetAcross ?? 0), -0.12, 0.12);
  const nominalSurge = inertialFormation ? courseVelocity.x + turnPace : velocity.x;
  const relativeSurge = nominalSurge + catchup * (velocity.x - nominalSurge);
  const closingAlignment = courseAlignment + catchup *
    (Math.max(0, Math.cos(chaseHeading * Math.PI / 180)) - courseAlignment);
  const accelerationPreview = inertialFormation ? clamp(0.35 * reference.alongAcceleration, -0.12, 0.12) : 0;
  const relativeRange = Math.hypot(position.x, position.y);
  const radialClosing = Math.max(-rangeRate,
    -(position.x * velocity.x + position.y * velocity.y) / Math.max(relativeRange, 0.1));
  const formationBraking = inertialFormation && radialClosing > 0.05
    && distanceM - radialClosing * 0.7 - radialClosing ** 2 / (2 * deceleration) < (0.72 + 0.10 * bow) * reference.distanceM;

  return {
    desiredBearingDeg: reference.bearingDeg,
    bearingErrorDeg: bearingError,
    angleWithinTolerance: Math.abs(bearingError) <= reference.angleToleranceDeg,
    positionErrorBodyM: positionError,
    positionErrorM: Math.hypot(positionError.x, positionError.y),
    headingErrorDeg: heading,
    zone, sideTurnAuthority:zone?.active ?? 0, paceFloor:zone?.floor ?? 0,
    speedLimitMps: speedLimit,
    relativeCorrectionSpeedMps: closing,
    relativeSurgeErrorMps: clamp(closing * closingAlignment + relativeSurge,
      inertialFormation ? -speedLimit : -config.maxReverseSpeedMps, speedLimit),
    accelerationPreviewMps: accelerationPreview,
    ...(calibrated?{calibratedPaceMps:calibrated.demand,calibratedThrottlePercent:calibrated.throttle}:{}),
    nearAndClosing: formationBraking || distanceM < 0.7 * reference.distanceM && position.x > 0 && velocity.x < 0,
    relativeVelocityBodyMps: { ...velocity },
    throttleLimitPercent: throttleLimit,
  };
}
export class RelativeImuControl {
 constructor(config){this.c=config;this.reset();}
 reset(){this.pwmSpeedMps=0;this.rear=new RearFollowObserver();this.reversal=new RearReversal();this.coastUntil=null;this.sternUntil=null;this.flankPivotUntil=-Infinity;this.lastCorner=-Infinity;this.pausedAt=-Infinity;this.recoverSign=0;this.slowAt=null;this.curveAt=null;this.curveAmount=0;this.arcControl=new UwbArcFollowControl(this.c);this.arcActive=false;this.at=null;this.measurementAt=null;this.distance=null;this.rangeRate=0;this.cruise=0;this.throttle=0;this.steering=0;this.bearing=null;this.gpsSpeed=new UwbGpsSpeedLoop(this.c);this.nmpc=new UwbRelativeNmpc(this.c);}
 pause(){
  this.arcControl.reset();
  if(this.c.relativeNmpc?.enabled){
   // Neutral actuators do not imply the hull stopped instantly. Retain the
   // bounded motion history/model through a short interruption.
   this.throttle=0;this.steering=0;this.nmpc.trackApplied(0,0);this.gpsSpeed.reset();return;
  }
  const cruise=this.cruise;this.reset();if(!this.c.rearStabilization)this.cruise=cruise;
 }
 trackApplied(throttle,steering){
  this.arcControl.trackApplied(throttle,steering);
  if(!this.c.relativeNmpc?.enabled)return;
  this.throttle=throttle;this.steering=steering;this.nmpc.trackApplied(throttle,steering);
 }
 updatePredictive({now,dt,d,preflight,telemetry,estimate,referenceThrottle,desiredClosing}){
  const c=this.c,safety=d<=c.safetyDistanceM;
  // The admitted posterior is already filtered. A second body-angle low-pass
  // lags vessel yaw and invents target lateral motion during an actual turn.
  const measuredBearing=wrap(preflight.azimuthDeg*c.bearingSign*c.bearingScale+c.bearingOffsetDeg);
  // Reuse the existing quality/acquisition gate. The enabled NMPC branch
  // replaces the PI actuator request with GPS-state-feedback optimization.
  const gps=this.gpsSpeed.update({now,telemetry,bearingDeg:this.bearing,rangeRateMps:this.rangeRate,
   desiredClosingMps:desiredClosing,appliedThrottle:this.throttle,stop:safety});
  const plan=safety?{feasible:false,reason:'holding_distance',mode:gps.active?'gps_imu':'uwb_imu_relative',path:[]}
   :this.nmpc.solve({now,telemetry,range:d,bearing:measuredBearing,estimate,referenceThrottle,gpsAvailable:gps.active});
  this.throttle=plan.feasible?plan.throttlePercent:0;
  this.steering=plan.feasible?plan.steeringDegrees:0;
  this.nmpc.trackApplied(this.throttle,this.steering);this.gpsSpeed.trackApplied(this.throttle,dt);
  this.cruise=clamp(this.cruise+(this.throttle-referenceThrottle)*dt,0,c.relativeThrottleLimitPercent);
  return {safe:true,reason:safety?'holding_distance':plan.feasible?'tracking':`nmpc_${plan.reason}`,
   status:safety?'holding':plan.feasible?'tracking':'waiting_target',pausePropulsion:!safety&&!plan.feasible,
   controlMode:'relative_manual',requiredFlightMode:'MANUAL',commandFrame:'BODY_RELATIVE',relativeImuControl:true,
   planner:'nmpc',nmpcActive:plan.feasible,nmpcMode:plan.mode,nmpc:plan,
   navigationAvailable:gps.active,navigationReason:gps.active?null:'uwb_imu_only',
   gpsSpeedControlActive:gps.active,gpsSpeedControlReason:gps.active?'gps_nmpc_state_feedback':gps.reason,
   speedControlMode:gps.active?'gps_nmpc_closed_loop':'uwb_relative_nmpc',
   measuredForwardSpeedMps:gps.active?gps.measuredForwardSpeedMps:null,
   absoluteSpeedObservable:gps.active,forwardSpeedMps:gps.active&&plan.feasible?plan.nominalSpeedMps:null,
   desiredSpeedMps:gps.active&&plan.feasible?plan.nominalSpeedMps:null,velocityNed:null,
   distanceM:d,bearingDeg:preflight.azimuthDeg*c.bearingSign*c.bearingScale+c.bearingOffsetDeg,
   controlBearingDeg:this.bearing,rangeRateMps:this.rangeRate,rangeErrorM:d-c.followingDistanceM,
   desiredClosingSpeedMps:desiredClosing,throttlePercent:this.throttle,steeringDegrees:this.steering,
   desiredThrottlePercent:this.throttle,yawRateDegS:plan.feasible?plan.yawRateDegS:0,
   yawRateRadS:plan.feasible?plan.yawRateDegS*Math.PI/180:0,
   holdingDistanceM:c.safetyDistanceM,hardStopResumeDistanceM:c.hardStopResumeDistanceM,
   speedFeedForwardSource:gps.active?'gps_state_feedback_nmpc':'relative_state_nmpc',
   relativeBodyM:{x:d*Math.cos(this.bearing*Math.PI/180),y:d*Math.sin(this.bearing*Math.PI/180)}};
 }
 update({now,preflight,telemetry,estimate,guidance,policy=null,reference=null}){
  const c=this.c,d=preflight.distanceM;
  const previousAt=this.arcActive?this.arcControl.at:this.at;
  if(!reference && c.rearStabilization && previousAt!==null && (now<previousAt || now-previousAt>c.navigationTimeoutMs))this.reset();
  const bearing=wrap(preflight.azimuthDeg*c.bearingSign*c.bearingScale+c.bearingOffsetDeg);
  // Jetson uses a continuous motor schedule across the beam. Other boats
  // keep the original rear-only tangent planner.
  const reversal=this.reversal;
  const measuredRear=!reference && !policy && c.rearStabilization && c.arcFollow?.bearing_turn_enabled
   && !c.relativeNmpc?.enabled && (!estimate || ['measured','recovering'].includes(estimate.source));
  const exit=measuredRear
   ? reversal.update(c,telemetry.uwb,preflight.yawDeg,preflight.measuredYawRateDegS,bearing,d) : null;
  const wideTurn=c.arcFollow?.bearing_turn_enabled?Math.abs(bearing)>=45:Math.abs(bearing)>90;
  if(!reference&&c.arcFollow?.enabled&&!policy&&wideTurn){
   const recent=this.at!==null&&now>=this.at&&now-this.at<=c.navigationTimeoutMs;
   const handover=this.arcActive||!recent?null:{throttle:this.throttle,steering:this.steering,rangeRate:this.rangeRate};
   this.arcActive=true;
   return this.arcControl.update({now,preflight,telemetry,estimate,handover});
  }
  if(this.arcActive){
   const {throttle,steering,rangeRate,at}=this.arcControl;
   const resume=!reference && !policy && c.rearStabilization && (!estimate || ['measured','recovering'].includes(estimate.source))
    ? this.arcControl.observerFor(telemetry.uwb) : null;
   const sameTarget=!c.rearStabilization || this.arcControl.sameTarget(telemetry.uwb);
   this.reset();
   if(sameTarget&&at!==null&&now>=at&&now-at<=c.navigationTimeoutMs){
    this.throttle=throttle;this.steering=steering;this.rangeRate=rangeRate;this.at=at;
    if(resume){this.rear=resume;this.reversal=reversal;}
   }
  }
  const dt=this.at===null?.1:clamp((now-this.at)/1000,.001,.25);
  const rawControl=telemetry.uwb?.controlSource==='raw'||telemetry.uwb?.directControl===true;
  const sampleAt=telemetry.uwb.measurementUpdatedAt;
  const observed=!estimate || ['measured','recovering'].includes(estimate.source);
  const rear=!reference && !c.relativeNmpc?.enabled && c.rearStabilization && !policy && observed && Number.isFinite(sampleAt)
   ? this.rear.update(c,{at:sampleAt,distance:d,bearing,yaw:preflight.yawDeg,yawRate:preflight.measuredYawRateDegS,now}) : null;
  if(rear){this.rangeRate=rear.rate;this.bearing=rear.bearing;}
  else this.bearing=rawControl||this.bearing===null?bearing:wrap(this.bearing+c.bearingFilterAlpha*wrap(bearing-this.bearing));
  if(!rear && observed && Number.isFinite(sampleAt) && (this.measurementAt===null || sampleAt>this.measurementAt)){
   if(this.distance!==null && this.measurementAt!==null && sampleAt-this.measurementAt<=c.uwbTimeoutMs){
    const sampleDt=(sampleAt-this.measurementAt)/1000;
    const measured=clamp((d-this.distance)/sampleDt,-3,3);
    const alpha=1-Math.pow(1-c.targetSpeedAlpha,sampleDt/.1);
    this.rangeRate+=alpha*(measured-this.rangeRate);
   }
   this.distance=d;this.measurementAt=sampleAt;
  }
  // Relative velocity responds to OUR acceleration too. A long target-motion
  // window is useful for prediction but introduces destabilizing feedback lag.
  this.at=now;
  const followingDistance=reference?.distanceM??c.followingDistanceM;
  const error=d-followingDistance;
  const controlled=Math.abs(error)<=c.rangeDeadbandM?0:error;
  const progress=clamp((d-c.distanceHoldUpperM)/Math.max(.01,c.safetyResumeDistanceM-c.distanceHoldUpperM),0,1);
  const approachLimit=c.closeApproachMaxSpeedMps*progress+c.rangeGain*Math.max(0,d-c.safetyResumeDistanceM);
  const deceleration=Math.max(.05,c.prediction.braking_deceleration_mps2??.3);
  const age=Math.max(0,(now-telemetry.uwb.measurementUpdatedAt)/1000);
  const reaction=.6+Math.min(age,c.uwbTimeoutMs/1000);
  const margin=Math.max(.05,c.prediction.measurement_noise_m??.12);
  const clearance=Math.max(0,d-(reference?c.safetyDistanceM:followingDistance)-margin);
  const brakingLimit=Math.max(0,Math.sqrt((deceleration*reaction)**2+2*deceleration*clearance)-deceleration*reaction);
  const desiredClosing=clamp(c.rangeGain*controlled,-c.maxReverseSpeedMps,Math.min(approachLimit,.5*brakingLimit,c.maxSpeedMps));
  const bearingReference=reference?bodyBearingConstraint(reference,c,d,this.cruise,deceleration,this.rangeRate,this,preflight.measuredYawRateDegS):null;
  const rateError=bearingReference?bearingReference.relativeSurgeErrorMps:desiredClosing+this.rangeRate;
  // PI on relative velocity learns thrust needed to match the other boat,
  // including a steady current load, without inventing either boat's speed.
  const nominalScale=c.relativeThrottleLimitPercent/c.maxSpeedMps;
  const kp = (bearingReference ? 1.15 : 2) * nominalScale;
  const ki = (bearingReference ? 0.58 : 0.4) * nominalScale;
  const feedForward=kp*(bearingReference?.accelerationPreviewMps??0);
  const previousCruise=this.cruise;
  this.cruise=clamp(this.cruise+ki*rateError*dt,0,c.relativeThrottleLimitPercent);
  let requested=this.cruise+kp*rateError+feedForward;
  if((requested>c.relativeThrottleLimitPercent && rateError>0)||(requested<0 && rateError<0))this.cruise=previousCruise;
  requested=clamp(this.cruise+kp*rateError+feedForward,0,c.relativeThrottleLimitPercent);
  const calibrated=Number.isFinite(bearingReference?.calibratedThrottlePercent);
  if(calibrated)requested=clamp(bearingReference.calibratedThrottlePercent,0,c.relativeThrottleLimitPercent);
  if(policy)requested=clamp(policy.nominalThrottlePercent,0,c.relativeThrottleLimitPercent);
  const path=telemetry.uwbPath;
  const pathReady=!reference&&!policy&&c.pathFollow?.enabled===true&&c.gpsSpeedClosedLoop?.enabled===true&&usableUwbPath(path,telemetry,now,c);
  if(!reference&&c.relativeNmpc?.enabled&&!rawControl&&!pathReady)return this.updatePredictive({now,dt,d,preflight,telemetry,estimate,
   referenceThrottle:requested,desiredClosing});
  const frontTurn=!reference&&!policy&&!pathReady?frontTurnReference(c,bearing):{active:false};
  const turnStandOff=Math.max(c.followingDistanceM,c.safetyDistanceM);
  const turnSpeed=Math.min(c.arcFollow.max_speed_mps,c.maxSpeedMps,
   c.commissioningMode?c.commissioningSpeedMps:c.maxSpeedMps,brakingLimit);
  const gps=reference?{active:false,reason:'side_relative'}:this.gpsSpeed.update({now,telemetry,bearingDeg:this.bearing,rangeRateMps:this.rangeRate,
   desiredClosingMps:desiredClosing,appliedThrottle:this.throttle,policySpeedMps:frontTurn.active?turnSpeed:policy?.nominalSpeedMps??(pathReady?path.desiredSpeedMps:undefined),
   stop:frontTurn.active?d<=turnStandOff:d<=c.safetyDistanceM});
  if(gps.active)requested=gps.throttlePercent;
  const feedback=rear && observed && !telemetry.uwb?.stereoFallback ? telemetry.surgeFeedback : null;
  const fitted=!!feedback && now>=feedback.at && now-feedback.at<=surgeModel.maxAgeMs;
  this.pwmSpeedMps=fitted ? advanceSurge(this.pwmSpeedMps,feedback.steadyMps,dt) : 0;
  const station=rear&&!gps.active&&!frontTurn.active?rearDemand(c,{...rear,reversal:exit},{
   pwmSpeedMps:fitted?this.pwmSpeedMps:null,
   distance:d,cruise:previousCruise,throttle:this.throttle,steering:this.steering,
   yawRate:preflight.measuredYawRateDegS,brakingLimit,dt}):null;
  if(station){this.rear.limitRestart(station,d,c);requested=station.requested;this.cruise=station.cruise;}
  const closing=Math.max(0,-this.rangeRate);
  const braking=closing>brakingLimit+.02 || station?.coast===true || bearingReference?.nearAndClosing === true;
  if(braking&&!station)requested=Math.min(requested,Math.max(0,this.throttle-c.throttleDecelPercentS*dt-kp*Math.max(0,closing-brakingLimit)));
  const pathActive=pathReady&&gps.active;
  const turn=bearingReference?guidance.command({headingErrorDeg:bearingReference.headingErrorDeg,
   measuredYawRateDegS:preflight.measuredYawRateDegS,maximumYawRateDegS:c.maxYawRateDegS})
   :pathActive?{speedScale:Math.max(0,Math.cos(path.headingErrorDeg*Math.PI/180)),desiredYawRateDegS:clamp(path.yawRateDegS,-c.maxYawRateDegS,c.maxYawRateDegS)}:policy?{speedScale:Math.max(0,Math.cos(policy.headingErrorDeg*Math.PI/180)),
   desiredYawRateDegS:clamp(policy.yawRateDegS,-c.maxYawRateDegS,c.maxYawRateDegS)}
   :guidance.command({headingErrorDeg:this.bearing,measuredYawRateDegS:preflight.measuredYawRateDegS,
    forwardSpeedMps:0,maximumYawRateDegS:c.maxYawRateDegS});
  const alignment=reference?1:clamp((c.bearingStopDeg-Math.abs(this.bearing))/(c.bearingStopDeg-c.bearingSlowdownDeg),0,1);
  const turnMinimum=frontTurn.active?minimumTurnThrottle(c,{distanceM:d,desiredSpeedMps:turnSpeed,
   braking,stopped:d<=turnStandOff,gpsActive:gps.active,observed}):0;
  if(frontTurn.active){
   if(!gps.active)requested=Math.min(requested*frontTurn.speedScale,turnModelThrottle(c,turnSpeed));
   requested=Math.max(requested,turnMinimum);
  }else if(!calibrated){
    const floor=reference?.useZone && reference.relativeBodyM.x > 0 && d >= 0.9 * reference.distanceM
      ? 0.92 * bearingReference.sideTurnAuthority : 0;
    requested*=station ? Math.pow(turn.speedScale*alignment,0.35) : Math.max(floor,turn.speedScale)*alignment;
  }
  if(reference?.useZone && !braking && !calibrated)requested=Math.max(requested,bearingReference.paceFloor);
  if(reference?.useZone && !braking && !calibrated && bearingReference.zone){
   requested += bearingReference.zone.mixture*(bearingReference.zone.throttle-requested);
  }
  const safety=frontTurn.active?d<=turnStandOff:d<=c.safetyDistanceM;
  const pathHolding=pathActive&&path.desiredSpeedMps<=1e-6;
  if(bearingReference)requested=Math.min(requested,bearingReference.throttleLimitPercent);
  const referenceHolding=bearingReference&&bearingReference.positionErrorM<.01
   &&Math.hypot(reference.relativeVelocityBodyMps.x,reference.relativeVelocityBodyMps.y)<.01&&this.cruise<.01;
  if(safety||pathHolding||referenceHolding){requested=0;this.cruise=Math.min(this.cruise,this.throttle);}
  const step=(requested<this.throttle?c.throttleDecelPercentS:c.throttleAccelPercentS)*dt;
  this.throttle+=clamp(requested-this.throttle,-step,step);
  if(safety || pathHolding || referenceHolding || braking || !frontTurn.active&&alignment===0)this.throttle=Math.min(this.throttle,requested);
  if(bearingReference)this.throttle=Math.min(this.throttle,bearingReference.throttleLimitPercent);
  // Track the applied actuator, including slew/braking/turn saturation. A
  // cruise-thrust integrator must not wind up behind a constrained output.
  if(rear&&safety)this.cruise=0;
  if(!station)this.cruise=policy?0:calibrated?this.throttle:
   clamp(this.cruise+(this.throttle-(this.cruise+kp*rateError+feedForward))*dt,0,c.relativeThrottleLimitPercent);
  // Deceleration must unwind learned thrust, not back-calculate a larger
  // cruise value against a negative proportional term and reapply thrust.
  if (bearingReference && rateError < 0 && (!reference.allowFarCatchup || braking)) {
   this.cruise = Math.min(this.cruise, this.throttle);
  }
  // Side following needs smaller differential thrust and more yaw damping.
  const sideTurnDemand = bearingReference ? clamp((Math.abs(bearingReference.headingErrorDeg) - 12) / 22, 0, 1) : 0;
  const boost = bearingReference?.sideTurnAuthority ?? 0;
  const sideSteeringLimit = Math.min(4 + 2.5 * sideTurnDemand + (bearingReference?.zone?.limit ?? 0) * boost, c.relativeSteeringLimitDeg);
  const sideSteeringGain = 0.52 + 0.12 * sideTurnDemand + (bearingReference?.zone?.boost ?? 0) * boost;
  const yawFeedForward=calibrated?clamp((reference.formationTurnRadS??0)*180/Math.PI,-5,5):0;
  let steering=station?station.steer:bearingReference
   ?clamp(sideSteeringGain * (turn.desiredYawRateDegS+yawFeedForward) - (0.12 + (bearingReference?.zone?.brake ?? 0) * boost) * preflight.measuredYawRateDegS, -sideSteeringLimit, sideSteeringLimit)
   :clamp(turn.desiredYawRateDegS/c.maxYawRateDegS*c.relativeSteeringLimitDeg,-c.relativeSteeringLimitDeg,c.relativeSteeringLimitDeg);
  if(bearingReference?.zone?.mixture && (!braking || bearingReference.zone.turnAway) && !calibrated) {
    steering+=bearingReference.zone.mixture*(bearingReference.zone.steer-steering);
    steering=clamp(steering,-c.relativeSteeringLimitDeg,c.relativeSteeringLimitDeg);
  }
  this.steering+=clamp(steering-this.steering,-c.steeringSlewDegS*dt,c.steeringSlewDegS*dt);
  if(safety||pathHolding||referenceHolding||(reference?.useZone && this.throttle<=0))this.steering=0;
  if(!reference)this.gpsSpeed.trackApplied(this.throttle,dt);
  return {...bearingReference,safe:true,reason:safety||pathHolding?'holding_distance':reference?'side_tracking':'tracking',status:safety||pathHolding?'holding':'tracking',
   ...(rear?{rearFollow:{targetDistanceM:c.followingDistanceM,targetBearingDeg:0,filteredDistanceM:rear.range,
    radialTrendMps:rear.trend,coasting:station?.coast===true,active:!!station}}:{}),
   ...(frontTurn.active?{frontTurn:{active:true,speedReferenceMps:safety?0:turnSpeed,
    minimumThrottlePercent:turnMinimum,gpsSpeedFeedback:gps.active}}:{}),
   controlMode:'relative_manual',requiredFlightMode:'MANUAL',commandFrame:'BODY_RELATIVE',
   pathFollowActive:pathActive,pathFollowReason:pathActive?'gps_path_follow':pathReady?'speed_feedback_pending':path?.active?'path_reference_unavailable':path?.reason||'disabled',
   guidanceBearingDeg:pathActive?path.headingErrorDeg:this.bearing,
   pathReference:path?{active:path.active,reason:path.reason,pointCount:path.pointCount,pathLengthM:path.pathLengthM,remainingM:path.remainingM,crossTrackErrorM:path.crossTrackErrorM,lookaheadM:path.lookaheadM,desiredSpeedMps:path.desiredSpeedMps,inputUpdatedAt:path.inputUpdatedAt}:null,
   relativeImuControl:true,navigationAvailable:gps.active,navigationReason:gps.active?null:'uwb_imu_only',
   gpsSpeedControlActive:gps.active,gpsSpeedControlReason:gps.reason,
   speedControlMode:gps.active?'gps_speed_closed_loop':'uwb_relative',
   measuredForwardSpeedMps:gps.active?gps.measuredForwardSpeedMps:null,
   speedErrorMps:gps.active?gps.speedErrorMps:null,
   absoluteSpeedObservable:gps.active,forwardSpeedMps:gps.active?gps.desiredSpeedMps:null,
   desiredSpeedMps:gps.active?gps.desiredSpeedMps:null,velocityNed:null,
   targetRadialSpeedMps:null,speedFeedForwardSource:gps.active?'gps_speed_pi':calibrated?'calibrated_pwm_pace':'learned_cruise_thrust',
   distanceM:d,bearingDeg:bearing,controlBearingDeg:this.bearing,rangeErrorM:error,rangeRateMps:this.rangeRate,
   pwmSpeedMps:fitted?this.pwmSpeedMps:null,
   desiredClosingSpeedMps:station?.approach??desiredClosing,relativeApproachLimitMps:approachLimit,brakingClosingLimitMps:brakingLimit,
   ...(reference?.useZone && !calibrated && bearingReference.zone?.oneProp && !safety
     ? { sidePivot:true } : {}),
   brakingActive:braking,learnedCruiseThrottlePercent:policy?null:this.cruise,desiredThrottlePercent:requested,
   throttlePercent:this.throttle,steeringDegrees:this.steering,
   holdingDistanceM:frontTurn.active?turnStandOff:c.safetyDistanceM,
   hardStopResumeDistanceM:frontTurn.active?turnStandOff+c.rangeDeadbandM:c.hardStopResumeDistanceM,
   yawRateDegS:turn.desiredYawRateDegS,yawRateRadS:turn.desiredYawRateDegS*Math.PI/180,
   relativeBodyM:{x:d*Math.cos(bearing*Math.PI/180),y:d*Math.sin(bearing*Math.PI/180)}};
 }
}
