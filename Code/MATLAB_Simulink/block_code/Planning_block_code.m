function [pursuitDeg, coneMode] = Planning(conesMsg)
Ld=0.5; Lwb=0.275; MAXDEG=28.8;
pursuitDeg=0; coneMode=0;
d=double(conesMsg.data(:)); L=numel(d); L=L-mod(L,3);
if L>=3
  C=reshape(d(1:L),3,[])'; C(:,1)=C(:,1)+Lwb;   % front-axle to rear-axle frame
  blue=C(C(:,3)==1,1:2); yel=C(C(:,3)==2,1:2);
  nB=size(blue,1); nY=size(yel,1);
  if nB>=1 && nY>=1
    coneMode=2;
    pts=zeros(nB,2); cnt=0;
    for i=1:nB
      [~,j]=min(hypot(yel(:,1)-blue(i,1),yel(:,2)-blue(i,2)));
      cnt=cnt+1; pts(cnt,:)=(blue(i,:)+yel(j,:))/2;
    end
    pts=pts(1:cnt,:); [~,o]=sort(pts(:,1)); pts=pts(o,:);
    pathXY=[0 0; pts]; laPt=pathXY(end,:);
    for k=1:size(pathXY,1)
      if hypot(pathXY(k,1),pathXY(k,2))>=Ld, laPt=pathXY(k,:); break; end
    end
    alpha=atan2(laPt(2),laPt(1));
    pursuitDeg=max(min(rad2deg(atan2(2*Lwb*sin(alpha),Ld)),MAXDEG),-MAXDEG);
  elseif nY>=1
    coneMode=1;   
  elseif nB>=1
    coneMode=-1;   
  end
end
end
