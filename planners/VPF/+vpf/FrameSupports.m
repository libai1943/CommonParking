function [supports,minimum]=FrameSupports(initial,vehicle,alpha,polygons)
frames=vpf.Frames([initial.x initial.y initial.theta],vehicle,alpha);
intervals=size(frames,1)-1;
supports=zeros(intervals*polygons.count*2,4);
minimum=inf;
for step=1:intervals
 corners=reshape(frames(step:step+1,:,:),8,2);
 edges=corners([3 4 5 6 7 8 1 2],:)-corners;
 edges=[edges;corners(2:2:end,:)-corners(1:2:end,:)];
 lengths=vecnorm(edges,2,2);
 axes=[edges(:,2),-edges(:,1)]./max(lengths,eps);
 axes=axes(lengths>1e-8,:);
 for obstacle=1:polygons.count
  directions=[polygons.A{obstacle};axes;-axes];
  support=max(polygons.vertices{obstacle}*directions',[],1);
  [gap,choice]=max(min(corners*directions',[],1)-support);
  minimum=min(minimum,gap);
  offset=2*((step-1)*polygons.count+obstacle-1);
  supports(offset+(1:2),:)=[(step-1:step)' repmat([directions(choice,:) support(choice)],2,1)];
 end
end
supports=unique(supports,'rows');
end
