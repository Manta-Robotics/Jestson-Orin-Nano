const finite = Number.isFinite;
const cloneKeys = (value, keys) => Object.fromEntries(keys.filter(k => value?.[k] !== undefined).map(k => [k,value[k]]));
const transportKeys=['kind','connected','port','baud','targetSampleRateHz','processedRateHz','processedFrames','rateLimitedFrames','expiredPendingFrames','expiredCaptureFrames','compute','reconnects','duplicateFrames','rxBytes','goodCount','heartbeatCount','checksumErrors','lengthErrors','noiseBytes','unsupportedVersions','coalescedPositions','positionRateHz','processingMode','workerState','workerThreadId','workerGeneration','workerRestarts','workerMailboxCoalesced','deliveryAgeMs','serialParserProcessId'];
const smoothingKeys=['responsiveEnabled','measurementChecksEnabled','measurementExpiryEnabled','name','enabled','parameters','warmupCount','smoothedStepRmsCm','sampleAgeMs','inputSampleAgeMs','outputMonotonicMs','input'];
const gateKeys=['enabled','thresholdMps','comparison','acceptedCount','rejectedCount','lastRejectedAt','lastRejectedSequenceId','lastRejectionReason'];
const sensorKeys = ['receiverId', 'anchorId', 'tagId', 'sequenceId', 'tagStatus', 'rxBytes', 'goodCount',
  'heartbeatCount', 'checksumErrors', 'lengthErrors', 'noiseBytes', 'unsupportedVersions', 'positionRateHz'];

// Symbol-keyed guard evidence stays out of public JSON telemetry.
const controlEvidence=Symbol('uwb control-only guard evidence');
const signature=p=>JSON.stringify([p.source,p.streamId,p.measurementUpdatedAt,p.updatedAt,
  (p.sensors||[]).map(s=>[s.receiverId,s.tagId])]);

// Public position contract. Incoming serial observations are only filter inputs;
// no diagnostic candidate can replace the admitted position here.
export class SmoothedUwbOutput {
  constructor({elevationVerified=false,elevationSign=1,elevationOffsetDeg=0,elevationTauMs=100}={}) {
    this.elevationVerified=elevationVerified;this.elevationSign=elevationSign;
    this.elevationOffsetDeg=elevationOffsetDeg;this.elevationTauMs=elevationTauMs;
    this.pitch=null;this.pitchAt=null;this.stream=null;
  }
  view(packet={},now=Date.now()) {
    const sm=packet.smoothing||{};
    const raw=packet.filter==='raw_passthrough_then_body_xy_fusion';
    const kalman=packet.filter==='position_cv_kalman_then_body_xy_fusion';
    const at=packet.measurementUpdatedAt;
    const ready=packet.online===true&&packet.fresh===true&&packet.measurementStatus==='trusted'
      &&sm.ready===true&&finite(at)&&at<=now&&(sm.measurementExpiryEnabled===false||now-at<=500)
      &&finite(packet.relativeXM)&&finite(packet.relativeYM)&&finite(packet.distanceM)&&finite(packet.azimuthDeg);
    const identity=JSON.stringify([packet.streamId,packet.activeReceiverIds,(packet.sensors||[]).map(s=>s.tagId)]);
    if(identity!==this.stream){this.stream=identity;this.pitch=null;this.pitchAt=null;}
    if(ready&&this.elevationVerified&&finite(packet.elevationDeg)&&Math.abs(packet.elevationDeg)<=90
      &&(this.pitchAt===null||at>this.pitchAt)) {
      const value=Math.max(-90,Math.min(90,packet.elevationDeg*this.elevationSign+this.elevationOffsetDeg));
      const dt=this.pitchAt===null?Infinity:at-this.pitchAt;
      this.pitch=raw||this.pitch===null||dt>500?value:this.pitch+(1-Math.exp(-dt/this.elevationTauMs))*(value-this.pitch);
      this.pitchAt=at;
    }
    const elevationReady=ready&&this.elevationVerified&&this.pitchAt===at&&finite(this.pitch);
    const out={...cloneKeys(packet,['positionKalman','source','filter','streamId','protocolVersion','updatedAt','measurementUpdatedAt','goodCount','fusionMode','bearingDisagreementDeg','positionDisagreementM','measurementNis']),
      coordinateSource:raw?'raw':kalman?'position_kalman':'smoothed',controlSource:raw?'raw':kalman?'position_kalman':'smoothed',online:ready,fresh:ready,
      distanceM:ready?packet.distanceM:null,azimuthDeg:ready?packet.azimuthDeg:null,
      relativeXM:ready?packet.relativeXM:null,relativeYM:ready?packet.relativeYM:null,
      elevationDeg:elevationReady?this.pitch:null,elevationValid:elevationReady,
      elevationStatus:!this.elevationVerified?'unverified_protocol_field':elevationReady?(raw?'raw':'smoothed'):'unavailable',
      measurementStatus:ready?'trusted':'unavailable',rejectionReason:ready?null:(packet.rejectionReason||'smoothed_position_unavailable'),
      receiverCount:ready?(packet.receiverCount||0):0,observingReceiverCount:ready?(packet.observingReceiverCount||0):0,
      activeReceiverIds:ready?[...(packet.activeReceiverIds||[])]:[],
      sensors: (packet.sensors || []).map(s => {
        const valid = ready && s.valid !== false;
        const fresh = ready && s.fresh !== false;
        const uncertainty = s.filterUncertaintyM;
        return { ...cloneKeys(s, sensorKeys), valid, fresh,
          measurementStatus: ready ? 'trusted' : 'unavailable',
          ...(valid && fresh && finite(uncertainty) && uncertainty >= 0 ? { filterUncertaintyM: uncertainty } : {}) };
      }),
      smoothing:{...cloneKeys(sm,smoothingKeys),ready,elevationSmoothed:elevationReady&&!raw},
      transport:cloneKeys(packet.transport,transportKeys),speedGate:cloneKeys(packet.speedGate,gateKeys)};
    out[controlEvidence]=Object.freeze({signature:signature(out),sensors:Object.freeze((packet.sensors||[]).map(s=>Object.freeze({
      ...cloneKeys(s,['receiverId','anchorId','tagId','valid','fresh','measurementStatus','rawDistanceM',
        'rawDistanceUpdatedAt','rawAzimuthDeg','rawRejectedAt','fovHalfDeg','receivedMeasurementAt',
        'mountYawDeg','positionXM','positionYM','filterUncertaintyM']),
      ...(s.rawObservation?{rawObservation:Object.freeze({...s.rawObservation})}:{}),
      ...(s.occlusionDiagnostics?{occlusionDiagnostics:Object.freeze({...s.occlusionDiagnostics})}:{})
    })))});
    return out;
  }
  controlView(packet={}) {
    const evidence=packet[controlEvidence];
    if(!evidence)return packet;
    if(evidence.signature!==signature(packet))return {...packet,online:false,fresh:false,rejectionReason:'guard_evidence_mismatch'};
    return {...packet,sensors:(packet.sensors||[]).map((s,i)=>({...s,...evidence.sensors[i]}))};
  }
}
