function [branches,times]=MeshOptions(options,first,second)
duration=sum(first(:))+sum(second(:));
times=linspace(0,duration,options.constraintNodes)';
weights=repmat(duration/(options.constraintNodes-1),options.constraintNodes,1);
weights([1 end])=weights([1 end])/2;
left=times<=sum(first(:));
branches={options,options};
branches{1}.meshTimes=times(left);
branches{1}.meshWeights=weights(left);
branches{2}.meshTimes=flipud(duration-times(~left));
branches{2}.meshWeights=flipud(weights(~left));
end
