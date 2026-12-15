function [value,gradient,H]=SignedPotential(q,points,v)
cp.Budget('check');n=size(q,2);value=-Inf(1,n);gradient=zeros(3,n);ct=cos(q(3,:));st=sin(q(3,:));
if nargout>2,H=zeros(3,n);end
if isempty(points),value=-ones(1,n);return;end
if exist('point_full_mex','file')==3
 limits=[v.lw+v.lf,v.lr,v.lb/2];
 if nargout>2,[value,gradient,H]=point_full_mex(q,points,limits);
 else,[value,gradient]=point_full_mex(q,points,limits);end
 return
end
% All obstacle samples at all time knots. MATLAB max keeps the first tie.
for first=1:48:n
 cols=first:min(n,first+47);co=ct(cols);si=st(cols);
 dx=points(:,1)-q(1,cols);dy=points(:,2)-q(2,cols);
 x=co.*dx+si.*dy;y=-si.*dx+co.*dy;
 rx=repmat(v.lw+v.lf,size(x));rx(x<0)=v.lr;ry=v.lb/2;
 px=1-abs(x)./rx;py=1-abs(y)/ry;[value(cols),ids]=max(min(px,py),[],1);
 ix=ids+(0:numel(cols)-1)*size(points,1);bx=px(ix)<=py(ix);
 gx=-sign(x(ix))./rx(ix);gy=-sign(y(ix))/ry;gx(~bx)=0;gy(bx)=0;
 gradient(:,cols)=[-co.*gx+si.*gy;-si.*gx-co.*gy;y(ix).*gx-x(ix).*gy];
 if nargout>2,H(:,cols)=[si.*gx+co.*gy;-co.*gx+si.*gy;-x(ix).*gx-y(ix).*gy];end
end
end
