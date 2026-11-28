function maxError = export_beam_fis(fisFile, headerFile, n)
% Export exact grid samples; C interpolates bilinearly between them.
% Inputs in order: E, DE. Outputs: [wp, wd] or one direct signed command.
% Example: err = export_beam_fis("controller.fis","Core/Inc/beam_fis_table.h",33)
if nargin < 3, n = 33; end
validateattributes(n,{'numeric'},{'scalar','integer','>=',3,'<=',81});
fis = readfis(fisFile);
assert(numel(fis.Inputs)==2 && any(numel(fis.Outputs)==[1 2]), ...
    'Expected two inputs and one or two outputs.');
outCount = numel(fis.Outputs);
for j = 1:2, fprintf('Input %d = %s\n',j,fis.Inputs(j).Name); end
for j = 1:outCount, fprintf('Output %d = %s\n',j,fis.Outputs(j).Name); end
eRange = fis.Inputs(1).Range;
dRange = fis.Inputs(2).Range;
e = linspace(eRange(1),eRange(2),n);
d = linspace(dRange(1),dRange(2),n);
[E,D] = ndgrid(e,d);
opt = evalfisOptions('NoRuleFiredMessage','error','EmptyOutputFuzzySetMessage','error');
y = evalfis(fis,[E(:) D(:)],opt);
assert(all(isfinite(y(:))),'Non-finite FIS output.');
[Em,Dm] = ndgrid((e(1:end-1)+e(2:end))/2,(d(1:end-1)+d(2:end))/2);
ym = evalfis(fis,[Em(:) Dm(:)],opt);
assert(all(isfinite(ym(:))),'Non-finite midpoint output.');
maxError = zeros(1,outCount);
for j = 1:outCount
    table = reshape(y(:,j),n,n);
    yi = interpn(e,d,double(single(table)),Em,Dm,'linear');
    maxError(j) = max(abs(yi(:)-ym(:,j)));
end
fprintf('Max absolute error at tested midpoints by output: %s\n',mat2str(maxError,5));
f = fopen(headerFile,'w');
assert(f>=0,'Cannot open output header.');
closer = onCleanup(@() fclose(f)); %#ok<NASGU>
fprintf(f,'#ifndef BEAM_FIS_TABLE_H\n#define BEAM_FIS_TABLE_H\n');
fprintf(f,'#define BB_HAS_FIS 1\n#define BB_GRID_N %dU\n#define BB_FIS_OUTPUTS %d\n',n,outCount);
fprintf(f,'#define BB_E_LOW (%.9ef)\n#define BB_E_HIGH (%.9ef)\n',eRange);
fprintf(f,'#define BB_DE_LOW (%.9ef)\n#define BB_DE_HIGH (%.9ef)\n',dRange);
for j = 1:outCount
    table = reshape(y(:,j),n,n);
    fprintf(f,'static const float bb_table_%d[BB_GRID_N][BB_GRID_N] = {\n',j);
    for i = 1:n
        fprintf(f,'    {');
        fprintf(f,'%.9ef,',table(i,1:end-1));
        fprintf(f,'%.9ef},\n',table(i,end));
    end
    fprintf(f,'};\n');
end
fprintf(f,'#endif\n');
end
