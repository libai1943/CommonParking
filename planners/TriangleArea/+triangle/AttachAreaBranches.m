function AttachAreaBranches(stream,initial,polygons,vertices,vehicle)
forward=vehicle.lw+vehicle.lf;rear=vehicle.lr;half=vehicle.lb/2;
lengthBody=forward+rear;
corners=[forward half; forward -half; -rear -half; -rear half];
cosine=cos(initial.theta(:));sine=sin(initial.theta(:));count=numel(cosine);
index=(1:count)';
fprintf(stream,'param body_edge:=\n');
for obstacle=1:numel(polygons)
 polygon=polygons{obstacle};edge=polygon([2:end 1],:)-polygon;
 normals=[edge(:,2),-edge(:,1)];coeff=[normals,-sum(normals.*polygon,2)];
 for corner=1:4
  xx=initial.x(:)+corners(corner,1)*cosine-corners(corner,2)*sine;
  yy=initial.y(:)+corners(corner,1)*sine+corners(corner,2)*cosine;
  signed=[xx yy ones(count,1)]*coeff';
  assert(all(max(signed,[],2)>0));
  branch=double(signed>0)*coeff;
  for dim=1:3
   fprintf(stream,sprintf('%%d %d %d %d %%.17g\\n',obstacle,corner,dim),[index branch(:,dim)]');
  end
 end
end
fprintf(stream,';\nparam obstacle_edge:=\n');
body=[vehicle.lb 0 -vehicle.lb*forward;-vehicle.lb 0 -vehicle.lb*rear;0 lengthBody -lengthBody*half;0 -lengthBody -lengthBody*half];
for vertex=1:size(vertices,1)
 dx=vertices(vertex,1)-initial.x(:);dy=vertices(vertex,2)-initial.y(:);
 local=[dx.*cosine+dy.*sine,dy.*cosine-dx.*sine,ones(count,1)];
 signed=local*body';
 assert(all(max(signed,[],2)>0));
 branch=double(signed>0)*body;
 for dim=1:3
  fprintf(stream,sprintf('%%d %d %d %%.17g\\n',vertex,dim),[index branch(:,dim)]');
 end
end
fprintf(stream,';\n');
end
