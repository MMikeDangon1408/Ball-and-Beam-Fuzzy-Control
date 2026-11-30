function maxError = beam_fis_grid_error(fis,eAxis,dAxis,table,options)
% Compare the C interpolation (single-precision samples) to MATLAB's FIS.
% Probe all cell centers as well as a separate fixed grid.
eCenters = (eAxis(1:end-1) + eAxis(2:end))/2;
dCenters = (dAxis(1:end-1) + dAxis(2:end))/2;
[E1,D1] = ndgrid(eCenters,dCenters);
[E2,D2] = ndgrid(linspace(-1,1,65));
e = [E1(:); E2(:)];
d = [D1(:); D2(:)];
reference = evalfis(fis,[e d],options);
interpolated = interpn(eAxis,dAxis,double(table),e,d,'linear');
assert(all(isfinite(reference)) && all(isfinite(interpolated)), ...
       'A validation point gave a non-finite output.');
maxError = max(abs(interpolated-reference));
end
