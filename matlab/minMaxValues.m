% minMaxValues.m
% ---------------
% Quick helper to read min/max values from coordinates.mot in radians.
% Useful when setting state bounds for the Moco problem in sweep_N.m.
%
% Edit the filter string (keyword) to match any coordinate name.
%
% Run from the main/input/ directory:
%   cd main/input
%   run ../../translated/minMaxValues.m

keyword = 'ankle';   % Change to 'hip_rotation', 'knee', etc.

% ── Read the .mot file, skipping the OpenSim header ──────────────────────────
mot_file = 'coordinates.mot';
fid = fopen(mot_file, 'r');
if fid < 0
    error('Cannot open %s', mot_file);
end

rows_to_skip = 0;
tline = fgetl(fid);
line_idx = 1;
while ischar(tline)
    if strcmpi(strtrim(tline), 'endheader')
        rows_to_skip = line_idx;
        break;
    end
    tline = fgetl(fid);
    line_idx = line_idx + 1;
end
fclose(fid);

% Read as table — first row after endheader is the column-name row
opts = detectImportOptions(mot_file, 'FileType', 'text', ...
    'NumHeaderLines', rows_to_skip, 'Delimiter', '\t');
T = readtable(mot_file, opts);
col_names = T.Properties.VariableNames;

% ── Filter columns matching the keyword ──────────────────────────────────────
matched = col_names(contains(lower(col_names), lower(keyword)));

if isempty(matched)
    fprintf('No columns matching "%s" found.\n', keyword);
else
    for k = 1:length(matched)
        col = matched{k};
        vals_deg = T.(col);
        min_deg  = min(vals_deg);
        max_deg  = max(vals_deg);
        min_rad  = deg2rad(min_deg);
        max_rad  = deg2rad(max_deg);
        fprintf("Column '%s':\n", col);
        fprintf('  Min = %.5f rad  (%.2f deg)\n', min_rad, min_deg);
        fprintf('  Max = %.5f rad  (%.2f deg)\n\n', max_rad, max_deg);
    end
end
