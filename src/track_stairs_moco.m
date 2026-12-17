% track_stairs_moco.m
% Muscle-driven tracking of stair ascent/descent using gait2392 and your coordinates (.sto)

import org.opensim.modeling.*

% ----- Project paths -----
root    = fullfile(fileparts(mfilename('fullpath')), '..'); % project root: repo checkout holding processed/ and models/ (edit to point at your data)
procDir = fullfile(root,'processed');
modelP  = fullfile(root,'models','gait2392','gait2392_simbody.osim');

% Utilities for struct<->OpenSim tables (needed to read time from .sto)
addpath(fullfile(getenv('USERPROFILE'),'Documents','OpenSim','4.5','Code','Matlab','Utilities'));

% Ensure meshes are found when visualizing
ModelVisualizer.addDirToGeometrySearchPaths('C:\OpenSim 4.5\Geometry');

% --------------- Helper: solve one trial ---------------
function solveOneTrial(modelP, coordsFile, tag)
    import org.opensim.modeling.*

    % Build MocoTrack
    track = MocoTrack();
    track.setName(['moco_' tag]);                                              % study name

    % Model pipeline: replace muscles with DeGroote 2016 and add small reserves
    mp = ModelProcessor(modelP);
    mp.append(ModOpReplaceMusclesWithDeGrooteFregly2016());                    % normalized_fiber_length states [DeGroote 2016]
    mp.append(ModOpAddReserves(250));                                          % robustness reserves
    track.setModel(mp);

    % Coordinate references and recommended options
    track.setStatesReference(TableProcessor(coordsFile));                       % positions file
    track.set_allow_unused_references(true);                                    % tolerate extra columns
    track.set_track_reference_position_derivatives(true);                       % spline positions to fill speeds

    % Time bounds from file (read with Utilities and cast to double)
    tab = TimeSeriesTable(coordsFile);
    T   = osimTableToStruct(tab);                                               % has .time
    t0  = double(T.time(1)); tf = double(T.time(end));
    track.set_initial_time(t0);
    track.set_final_time(tf);
    track.set_mesh_interval(0.02);                                              % typical gait mesh

    % Initialize, add effort goal, and set broad wildcard bounds (safety)
    study   = track.initialize();                                               % creates MocoProblem [MocoTrack]
    problem = study.updProblem();                                               % edit problem [MocoProblem]
    problem.addGoal(MocoControlGoal('effort'));                                 % minimal effort

    % Wildcard bounds (apply even after DeGroote replacement)
    problem.setStateInfoPattern('/forceset/.*/activation',               MocoBounds(0,1));        % activations
    problem.setStateInfoPattern('/forceset/.*/normalized_fiber_length',  MocoBounds(0.2,1.8));    % DeGroote state
    problem.setControlInfoPattern('/forceset/.*/excitation',             MocoBounds(0,1));        % excitations

    % Solve and visualize
    solution = study.solve();
    study.visualize(solution);
end

% --------------- Run both trials ---------------
solveOneTrial(modelP, fullfile(procDir,'stairUp_coordinates.sto'),   'stairUp');
solveOneTrial(modelP, fullfile(procDir,'stairDown_coordinates.sto'), 'stairDown');
