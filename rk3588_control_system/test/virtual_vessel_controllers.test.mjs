import test from 'node:test';
import assert from 'node:assert/strict';
import {VesselTracker} from '../backend/vessel_tracker.js';
import {uwbRelativeObservation,selectRelativeControlTelemetry} from '../backend/relative_position_control.js';
import {UwbFollowController} from '../backend/uwb_follow.js';
import {UwbSideFollowController} from '../backend/uwb_side_follow_jetson.js';
test('rear and side consume the same virtual vessel and stay neutral on dual loss', () => {
    const config={jetson_uwb_only:true,execution_mode:'relative_imu',uwb_timeout_ms:450,
        bearing_sign:-1,bearing_scale:.8,bearing_offset_deg:4,safety_distance_m:.3,
        following_distance_m:1,side_receiver_fov_half_deg:110,side_follow:{distance_m:2}};
    const controllers=[new UwbFollowController(config),new UwbSideFollowController(config)];
    const tracker=new VesselTracker();
    const task={target_type:'vessel',model_id:'m',request_id:'test',generation:2,requested_at_ms:1000,owners:['follow'],worker_state:'ready'};
    const modes=[];
    for(let i=0;i<56;i++){
        const now=2000+i*50;
        const u={online:true,fresh:true,measurementStatus:'trusted',measurementUpdatedAt:now,streamId:'sensor',
            sensors:[{receiverId:1,tagId:'one',valid:true}],distanceM:3.1,azimuthDeg:0,followBearingDeg:4};
        const radio=i>=28&&i<43?{online:false,fresh:false,measurementStatus:'unavailable'}:u;
        const m={ts:now,xy:i<13||i>=43?[.27,3.02]:null,score:.86,box:[230,240,322,300],ray:[0,0,.08,Math.sqrt(1-.08**2)]};
        const feed={at:now,request:'test',generation:2,views:[null,i>=20&&i<43?null:m,null]};
        const uwb=uwbRelativeObservation(radio,{now,target:'vessel'});
        const fusion=tracker.step({uwb,radio,task,feed,now});
        const telemetry=selectRelativeControlTelemetry({now,source:'uwb+vision',target:'vessel',fusion,telemetry:{
            armed:true,flightMode:'MANUAL',pilotSteering:{ready:true,type:3},attitude:{yaw:0,yawRateDegS:0,updatedAt:now},uwb:radio}});
        const mode=fusion.tracker.mode;
        if(mode!==modes.at(-1))modes.push(mode);
        for(const controller of controllers){
            const pre=controller.preflight({now,connected:true,telemetry,controlMode:'relative_manual'});
            const output=controller.update({now,connected:true,telemetry,controlMode:'relative_manual'});
            if(fusion.observation){
                assert.equal(telemetry.targetBoat.id,'test-2');
                assert.ok(pre.safe,pre.reason);
                const [x,y]=telemetry.targetBoat.position;
                assert.ok(Math.abs(pre.distanceM-Math.hypot(x,y))<1e-5);
                assert.ok(Math.abs((pre.azimuthDeg*-.8+4)-Math.atan2(x,y)*180/Math.PI)<1e-5);
            }else{
                assert.equal(telemetry.targetBoat,undefined);
                assert.equal(pre.safe,false);
                assert.equal(output.throttlePercent,0);
                assert.equal(output.steeringDegrees,0);
            }
        }
    }
    assert.deepEqual(modes,['tracking','bearing_range','uwb_only','predicting','lost','tracking']);
});
