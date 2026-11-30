function fis = apply_editor_data(fis,memberships,rules)
for axis = 1:3
    rows = memberships{axis};
    for k = 1:size(rows,1)
        parameters = bb_fis_tools.mf_parameters(rows{k,1},rows{k,2},rows{k,3});
        newMf = fismf(rows{k,2},parameters,'Name',rows{k,1});
        if axis <= 2
            fis.Inputs(axis).MembershipFunctions(k) = newMf;
        else
            fis.Outputs.MembershipFunctions(k) = newMf;
        end
    end
    if axis <= 2
        assertCoverage(fis.Inputs(axis));
    end
end
outputs = memberships{3}(:,1);
allRules = fis.Rules;
for k = 1:numel(allRules)
    left = allRules(k).Antecedent;
    index = find(strcmp(outputs,rules{left(1),left(2)}),1);
    assert(~isempty(index),'Mỗi ô trong bảng luật phải chọn một ngõ ra Sugeno.');
    allRules(k).Consequent = index;
end
fis.Rules = allRules;
end

function assertCoverage(variable)
mfs = variable.MembershipFunctions;
knots = variable.Range(:).';
for k = 1:numel(mfs)
    knots = [knots mfs(k).Parameters(:).']; %#ok<AGROW>
end
knots = unique(knots(knots >= variable.Range(1) & knots <= variable.Range(2)));
samples = [knots, (knots(1:end-1)+knots(2:end))/2];
coverage = zeros(size(samples));
for k = 1:numel(mfs)
    coverage = coverage + feval(mfs(k).Type,samples,mfs(k).Parameters);
end
assert(all(coverage > 0),'Các MF của %s để hở miền [-1, 1]. Kiểm tra lại các mốc.',variable.Name);
end
