function descriptors = ExportSceneDescriptors()
%EXPORTSCENEDESCRIPTORS Quantities measured from the frozen case geometry.
root=SetupCommonParking();cfg=BenchmarkConfig();rows=cell(1,12);
for i=1:12
    c=LoadCase(i);q=c.task;
    [~,gap]=parking.FootprintClearance([q.x0 q.y0 q.theta0;q.xf q.yf q.thetaf],c,0);
    row=struct('case',i,'obstacles',c.obstacle.num_obs, ...
        'start_goal_distance_m',hypot(q.xf-q.x0,q.yf-q.y0), ...
        'heading_change_deg',abs(atan2(sin(q.thetaf-q.theta0),cos(q.thetaf-q.theta0)))*180/pi, ...
        'start_clearance_lower_bound_m',gap(1),'goal_clearance_lower_bound_m',gap(2), ...
        'minimum_turning_radius_m',cfg.vehicle.turning_radius_min);
    assert(all(gap>0),'CommonParking:EndpointCollision','Case %d endpoint contact',i);
    rows{i}=row;
end
descriptors=[rows{:}];
fid=fopen(fullfile(root,'docs','SCENE_DESCRIPTORS.json'),'w');guard=onCleanup(@()fclose(fid));
fwrite(fid,jsonencode(descriptors,PrettyPrint=true),'char');
end
