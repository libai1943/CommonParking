function data = NlpColumns(data,names,values,origin)
% Each column is a separate one-dimensional indexed coefficient or state.
if nargin<4,origin=1;end
names=strsplit(names);
if isempty(values),values=zeros(0,numel(names));end
assert(size(values,2)==numel(names),'Wrong number of NLP columns');
for k=1:numel(names)
    data.(names{k})=cp.NlpArray(values(:,k),origin);
end
end
