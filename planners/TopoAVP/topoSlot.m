function [P,Q,parallel]=topoSlot(c)
% Nominal semantic markings, in goal-aligned coordinates. The CommonParking
% case files have target poses and obstacles but no semantic corner layer.
% Columns: nominal length, width, entrance (-x=1, +y=2, +x=3, -y=4).
% These rectangles neither replace the obstacles nor define a candidate path.
labels=[7.00 2.45 2; 5.90 2.45 2; 5.15 2.88 3; 5.15 2.90 3; ...
 5.30 2.40 2; 5.35 3.10 3; 5.35 2.40 3; 6.10 2.75 2; ...
 7.30 2.40 2; 5.50 3.55 3; 5.35 3.35 1; 5.60 3.45 4];
i=c.id;L=labels(i,1);W=labels(i,2);edge=labels(i,3); parallel=ismember(edge,[2 4]);
v=c.vehicle;t=c.task;axes=[cos(t.thetaf) sin(t.thetaf);-sin(t.thetaf) cos(t.thetaf)];
order=mod((0:3)+edge-1,4)+1;
corners=[-1 -1;-1 1;1 1;1 -1]/2;corners=corners(order,:);
P=(corners.*[L W]+[v.length/2-v.lr 0])*axes+[t.xf t.yf];
if parallel,Q=corners.*[6.20 2.60];else,Q=corners.*[5.30 2.65];end
end

