function result = ExportPlan(c,varargin)
% CommonParking output adapter; feedbackparking.Plan remains unchanged.
% Fixed dense resampling preserves each native gear run and every cusp.
cp.Budget('check');
result=feedbackparking.Plan(c,varargin{:});
if ~result.status.success,return;end
result=feedbackparking.ResampleResult(result,c,0.001);
end
