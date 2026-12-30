function ExportBatch(folder)
% Convert fresh, paired submissions into receipts for the independent evaluator.
root=SetupCommonParking();addpath(fullfile(root,'scoring'));
ExportFreshReceipts(fullfile(folder,'native'),fullfile(folder,'receipts'));
end
