function field = NlpArray(values,origin)
% Serialize a dense tensor in MATLAB column-major order with explicit labels.
% The default denotes a one-based vector, including a one-element vector.
if nargin<2,origin=1;end
assert(isnumeric(values)&&isreal(values)&&all(isfinite(values),'all'),'Invalid numerical NLP data.');
if isscalar(origin)
    assert(isvector(values)||isempty(values));dims=numel(values);
else
    dims=arrayfun(@(k)size(values,k),1:numel(origin));
    assert(prod(dims)==numel(values),'NLP tensor rank mismatch.');
end
field=struct('origin',origin,'shape',dims,'values',values(:));
end
