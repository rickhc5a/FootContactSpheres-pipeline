function points = load_vtp(rel_path, scale_factors)
% LOAD_VTP  Load vertex coordinates from an ASCII VTK PolyData (.vtp) file.
%
%   points = load_vtp(rel_path, scale_factors)
%
%   rel_path      - path relative to this file's directory
%   scale_factors - 1x3 or 3x1 scale applied element-wise to [x y z]
%
%   Returns Nx3 array of scaled 3-D point coordinates.
%
%   Note: The .vtp must be in ASCII (not binary appended) format.
%         Run vtpbinary2ascii.m first if needed.

[script_dir, ~, ~] = fileparts(mfilename('fullpath'));
abs_path = fullfile(script_dir, rel_path);

if ~exist(abs_path, 'file')
    error('load_vtp: file not found: %s', abs_path);
end

% Parse using XML DOM
try
    dom = xmlread(abs_path);
catch ME
    error('load_vtp: xmlread failed on %s — is it ASCII format?\n%s', abs_path, ME.message);
end

% Find DataArray node inside <Points>
points_nodes = dom.getElementsByTagName('Points');
if points_nodes.getLength() == 0
    error('load_vtp: No <Points> element found in %s', abs_path);
end

data_arrays = points_nodes.item(0).getElementsByTagName('DataArray');
if data_arrays.getLength() == 0
    error('load_vtp: No <DataArray> inside <Points> in %s', abs_path);
end

raw_text = char(data_arrays.item(0).getTextContent());
vals = str2double(strsplit(strtrim(raw_text)));
vals = vals(~isnan(vals));

if mod(length(vals), 3) ~= 0
    error('load_vtp: Point data length (%d) is not divisible by 3', length(vals));
end

pts = reshape(vals, 3, [])';   % Nx3: each row is [x y z]
scale_factors = scale_factors(:)';  % ensure row vector
points = pts .* scale_factors;
end
