classdef LPVModelTest < matlab.unittest.TestCase
    % main.m builds the gridded LPV short-period model with the bundled
    % LPVTools v1.0. MATLAB only: LPVTools needs MATLAB. Running it in CI on
    % both R2024b and the latest release catches LPVTools breakage early.
    % Run from the repository root:  results = runtests("tests")

    properties (Constant)
        RepoDir = fileparts(fileparts(mfilename("fullpath")))
    end

    methods (TestClassSetup)
        function enterRepository(testCase)
            % The test runner does not keep the repository root as the
            % current folder, and main.m is a script found by name.
            here = pwd;
            testCase.addTeardown(@() cd(here));
            cd(testCase.RepoDir);
            addpath(testCase.RepoDir);
            setup_paths
        end
    end

    methods (TestMethodTeardown)
        function clearBaseWorkspace(~)
            evalin("base", "clear");
        end
    end

    methods (Test)
        function mainBuildsTheLpvModel(testCase)
            evalin("base", "main");
            Glpv = evalin("base", "Glpv");

            testCase.verifyClass(Glpv, "pss");
            testCase.verifyEqual(size(Glpv), [4 1]);   % [alpha q Az delta_e] <- elevator command
            domain = Glpv.Domain;
            testCase.verifyEqual(sort(domain.IVName(:)), {'eta1'; 'eta2'});
            ivdata = domain.IVData;
            testCase.verifyEqual(ivdata{1}(:).', [0 0.5 1]);
            testCase.verifyEqual(ivdata{2}(:).', [0 0.5 1]);

            % At a grid point the LPV model is the short-period model of
            % shortperiod_model with main.m's first-order actuator (tau_a = 1 s).
            for eta = [0 0; 1 0; 0 1; 1 1].'
                [Gsp, op] = shortperiod_model(20, 300, eta(1), eta(2));
                tau_a = 1;
                A = [Gsp.A, Gsp.B; 0 0 -1/tau_a];
                B = [0; 0; 1/tau_a];
                C = [1 0 0; 0 1 0; op.Zalpha 0 op.Zdelta; 0 0 1];
                G = Glpv.value('eta1', eta(1), 'eta2', eta(2));   % LPVTools expects char, not string
                testCase.verifyEqual(G.A, A, "RelTol", 1e-12);
                testCase.verifyEqual(G.B, B, "RelTol", 1e-12);
                testCase.verifyEqual(G.C, C, "RelTol", 1e-12);
                testCase.verifyEqual(G.D, zeros(4, 1));
            end
        end
    end
end
