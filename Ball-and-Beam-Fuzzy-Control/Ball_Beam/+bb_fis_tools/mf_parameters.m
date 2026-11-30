function parameters = mf_parameters(label,kind,entry)
% Decode one editable table cell without evaluating MATLAB expressions.
parts = regexp(strtrim(char(entry)),'\s+','split');
parameters = str2double(parts);
assert(all(isfinite(parameters)) && isreal(parameters), ...
    '%s cần các số hữu hạn, dùng dấu chấm thập phân và cách nhau bằng khoảng trắng.', label);
switch kind
    case 'trimf'
        assert(numel(parameters)==3 && all(diff(parameters)>=0) && parameters(1)<parameters(3), ...
            '%s cần ba mốc a b c với a ≤ b ≤ c và a < c.',label);
    case 'trapmf'
        assert(numel(parameters)==4 && all(diff(parameters)>=0) && parameters(1)<parameters(4), ...
            '%s cần bốn mốc a b c d với a ≤ b ≤ c ≤ d và a < d.',label);
    case 'constant'
        assert(isscalar(parameters) && abs(parameters)<=1, ...
            '%s cần một hằng số trong [-1, 1].',label);
end
end
