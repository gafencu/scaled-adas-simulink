function [throttleUs, steeringUs] = Controller(scanMsg, pursuitDeg, coneMode, stopMsg, enableMotion)

persistent tsrState tsrCount coolCount prevSteerDeg prevMeanR stallSteps throttleBoost lastScanT staleSteps
if isempty(tsrState)
  tsrState=0; tsrCount=0; coolCount=0; prevSteerDeg=0; prevMeanR=-1; stallSteps=1000; throttleBoost=0; lastScanT=-1; staleSteps=0;
end
STALE_STEPS=8;                                   % ~0.53 s at 15 Hz
scanT=double(scanMsg.header.stamp.sec)+1e-9*double(scanMsg.header.stamp.nanosec);
if scanT~=lastScanT, lastScanT=scanT; staleSteps=0; else, staleSteps=staleSteps+1; end
scanStale=(staleSteps>STALE_STEPS);
DT=1/15;
NEUTRAL=1500; CRUISE=1560; SCENTER=1500; SMIN=1100; SMAX=1900; SSIGN=-1;
MAXDEG=28.8; SGAIN=(SMAX-SCENTER)/MAXDEG; KP=0.7; TAU=0.08; RATE_DPS=150;MAXR=3.0; FRONTFOV=160; OFFSET=0; 
STOPD=0.25; SAFED=0.60; HOLD=45; COOL=180; CORR=0.13;
THR_MAX=1590; THR_STEP=3; MOT_DELTA=0.03; STALL_STEPS=6; CURVE_K=0.05;

ranges=double(scanMsg.ranges); n=numel(ranges);
angles=double(scanMsg.angle_min)+(0:n-1)'*double(scanMsg.angle_increment)+deg2rad(OFFSET);
angles=mod(angles+pi,2*pi)-pi; r=ranges(:);
r(~isfinite(r)|r<=0)=MAXR; r=min(r,MAXR);
sel=abs(angles)<=deg2rad(FRONTFOV/2); fR=r(sel); fA=angles(sel);
frontMin=MAXR; gapDeg=0; meanR=MAXR;
if ~isempty(fR)
  meanR=mean(fR);
  fx=fR.*cos(fA); fy=fR.*sin(fA);
  inC=(fR<MAXR) & (abs(fy)<CORR);          % +-CORR m corridor
  if any(inC), frontMin=min(fx(inC)); end
  w=max(1,round(numel(fR)/40)); sR=movmean(fR,w); free=sR>=0.7*max(sR);
  bStart=0; bLen=0; cs=0; cl=0;
  for i=1:numel(free)
    if free(i)
      if cl==0, cs=i; end
      cl=cl+1; if cl>bLen, bLen=cl; bStart=cs; end
    else
      cl=0;
    end
  end
  if bLen>0, tgt=mean(fA(bStart:bStart+bLen-1)); else, [~,ix]=max(sR); tgt=fA(ix); end
  gapDeg=rad2deg(tgt);
end

if coneMode==2, target=KP*pursuitDeg;
elseif coneMode==1, target=MAXDEG;
elseif coneMode==-1, target=-MAXDEG;
else, target=KP*gapDeg; end

beta=DT/(TAU+DT); sm=prevSteerDeg+beta*(target-prevSteerDeg);
mx=RATE_DPS*DT; st=max(min(sm-prevSteerDeg,mx),-mx);
steerDeg=max(min(prevSteerDeg+st,MAXDEG),-MAXDEG); prevSteerDeg=steerDeg;

if prevMeanR<0, prevMeanR=meanR; end
if abs(meanR-prevMeanR)>MOT_DELTA, stallSteps=0; else, stallSteps=stallSteps+1; end
prevMeanR=meanR; moving=(stallSteps<STALL_STEPS);

stopSeen=(double(stopMsg.data)~=0);
if tsrState==0
  if stopSeen && coolCount<=0, tsrState=1; tsrCount=0; end
else
  tsrCount=tsrCount+1; if tsrCount>=HOLD, tsrState=0; coolCount=COOL; end
end
if coolCount>0, coolCount=coolCount-1; end

if enableMotion>0.5
  if tsrState==1 || frontMin<STOPD || scanStale
    throttleUs=NEUTRAL; throttleBoost=0;
  else
    if frontMin<SAFED
      sc=(frontMin-STOPD)/(SAFED-STOPD); base=round(NEUTRAL+sc*(CRUISE-NEUTRAL));
    else
      base=CRUISE;
    end
       if ~moving
      throttleBoost=min(throttleBoost+THR_STEP,THR_MAX-CRUISE);
    else
      throttleBoost=max(throttleBoost-1,0);
    end
    curveF=1-CURVE_K*abs(steerDeg)/MAXDEG;
    throttleUs=NEUTRAL+round((min(base+throttleBoost,THR_MAX)-NEUTRAL)*curveF);
  end
else
  throttleUs=NEUTRAL; throttleBoost=0;
end
steeringUs=round(min(max(SCENTER+SSIGN*SGAIN*steerDeg,SMIN),SMAX));
throttleUs=round(min(max(throttleUs,1000),2000));
end