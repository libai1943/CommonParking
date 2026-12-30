function data = AttachAreaBranches(data,initial,polygons,vertices,vehicle)
forward=vehicle.lw+vehicle.lf;rear=vehicle.lr;half=vehicle.lb/2;
lengthBody=forward+rear;
corners=[forward half; forward -half; -rear -half; -rear half];
cosine=cos(initial.theta(:));sine=sin(initial.theta(:));count=numel(cosine);
bodyEdge=zeros(count,numel(polygons),4,3);
for obstacle=1:numel(polygons)
 polygon=polygons{obstacle};edge=polygon([2:end 1],:)-polygon;
 normals=[edge(:,2),-edge(:,1)];coeff=[normals,-sum(normals.*polygon,2)];
 for corner=1:4
  xx=initial.x(:)+corners(corner,1)*cosine-corners(corner,2)*sine;
  yy=initial.y(:)+corners(corner,1)*sine+corners(corner,2)*cosine;
  signed=[xx yy ones(count,1)]*coeff';
  assert(all(max(signed,[],2)>0));
  branch=double(signed>0)*coeff;
  bodyEdge(:,obstacle,corner,:)=reshape(branch,count,1,1,3);
 end
end
data.body_edge=cp.NlpArray(bodyEdge,[1 1 1 1]);
obstacleEdge=zeros(count,size(vertices,1),3);
body=[vehicle.lb 0 -vehicle.lb*forward;-vehicle.lb 0 -vehicle.lb*rear;0 lengthBody -lengthBody*half;0 -lengthBody -lengthBody*half];
for vertex=1:size(vertices,1)
 dx=vertices(vertex,1)-initial.x(:);dy=vertices(vertex,2)-initial.y(:);
 local=[dx.*cosine+dy.*sine,dy.*cosine-dx.*sine,ones(count,1)];
 signed=local*body';
 assert(all(max(signed,[],2)>0));
 branch=double(signed>0)*body;
 obstacleEdge(:,vertex,:)=reshape(branch,count,1,3);
end
data.obstacle_edge=cp.NlpArray(obstacleEdge,[1 1 1]);
end
