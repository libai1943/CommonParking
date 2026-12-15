function [ell,g,H]=Penalty(q,ctx)
% Eq. (2)-(5): exact rectangular smooth penalty at all 12 perimeter points.
cp.Budget('check');
n=size(q,2);ell=zeros(1,n);g=zeros(3,n);H=zeros(3,3,n);e=ctx.options.smoothing;
a=ctx.points(:,1);b=ctx.points(:,2);ct=cos(q(3,:));st=sin(q(3,:));
dx=a*ct-b*st;dy=a*st+b*ct;wx=q(1,:)+dx;wy=q(2,:)+dy;
for j=1:size(ctx.rectangles,1)
 z=ctx.rectangles(j,:);c=cos(z(3));s=sin(z(3));xx=wx-z(1);yy=wy-z(2);
 [S,S1,S2]=window(c*xx+s*yy,z(4),e);[N,N1,N2]=window(-s*xx+c*yy,z(5),e);
 d1=S1.*N;d2=S.*N1;gx=c*d1-s*d2;gy=s*d1+c*d2;
 ell=ell+sum(S.*N,1);g=g+[sum(gx,1);sum(gy,1);sum(dx.*gy-dy.*gx,1)];
 if nargout>2
  h11=S2.*N;h22=S.*N2;h12=S1.*N1;
  xx=c*c*h11+s*s*h22-2*s*c*h12;yy=s*s*h11+c*c*h22+2*s*c*h12;xy=c*s*(h11-h22)+(c*c-s*s)*h12;
  xt=xy.*dx-xx.*dy;yt=yy.*dx-xy.*dy;tt=yt.*dx-xt.*dy-gx.*dx-gy.*dy;
  k=[sum(xx,1);sum(xy,1);sum(xt,1);sum(yy,1);sum(yt,1);sum(tt,1)];
  H=H+reshape(k([1,2,3,2,4,5,3,5,6],:),3,3,n);
 end
end
ell=ctx.options.obstacleWeight*ell;g=ctx.options.obstacleWeight*g;H=ctx.options.obstacleWeight*H;
end
function [q,g,h]=window(x,L,e)
a=x+L/2;b=x-L/2;sa=1./sqrt(e^2+a.*a);sb=1./sqrt(e^2+b.*b);
q=.5*(a.*sa-b.*sb);sa2=sa.*sa;sb2=sb.*sb;sa3=sa.*sa2;sb3=sb.*sb2;g=.5*e^2*(sa3-sb3);h=1.5*e^2*(-a.*sa3.*sa2+b.*sb3.*sb2);
end
