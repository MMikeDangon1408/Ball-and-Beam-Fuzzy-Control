function [files,ids] = keil_files(projectRoot)
files = {fullfile(projectRoot,'Fuzzy.fis'), ...
         fullfile(projectRoot,'Core','Inc','beam_fis_table.h')};
ids = repmat({''},size(files));
for k = 1:numel(files)
    if isfile(files{k})
        ids{k} = bb_fis_id(files{k});
    end
end
end
