classdef Path < handle
    %PATH
    %   Detailed explanation goes here
    
    properties
        wayPoints (:,6) double % Waypoints for generate the path.
        numberOfPoints uint32  % Number of waypoints.
        actualPoint uint32     % Actual waypoint.
        goalAchieved = 0;      % Counter of goal achieved point.
        type                   % Type of generated path from waypoints.
        distributionOfPoints   % Discrete or continuous trajectory
        trajectory (:,6)       % Trajectories.
        distanceTolerance = 5e-2;
    end
    
    methods
        function obj = Path(waypointsMatrix, varargin)
            %PATH Construct an instance of this class
            %
            % Change of number of input
            switch nargin
                case 1
                    typeOfTrajectory = "point2point";
                    %initialPoint = zeros(1,6);
                case 2
                    typeOfTrajectory = varargin{1};
                    %initialPoint = zeros(1,6);
                case 3
                    typeOfTrajectory = varargin{1};
                    %initialPoint = varargin{2};
                otherwise
                    typeOfTrajectory = "point2point";
                    %initialPoint = zeros(1,6);
            end
            % Properties initialization
            %waypointsMatrix = [initialPoint;waypointsMatrix];
            obj.wayPoints = waypointsMatrix;
            obj.numberOfPoints = size(waypointsMatrix,1);
            obj.actualPoint = 2;
            obj.type = typeOfTrajectory;
            % Compute and generate default path
            if(strcmp(typeOfTrajectory,"point2point"))
                obj.trajectory = waypointsMatrix;
                obj.distributionOfPoints = "Discrete";
            end
        end
        %%*****************************************************************
        %% Discrete trajectories functions - Step response Waypoint set
        %%*****************************************************************
        function UpdatePoint(obj)
            %UPDATEPOINT
            %
            if(obj.actualPoint < obj.numberOfPoints)
                obj.actualPoint = obj.actualPoint + 1;
            else
                obj.goalAchieved = 1;
            end       
        end

        function dist = distance2Waypoint(obj,x)
            %DISTANCE2WAYPOINT
            %
            dist = 0;
            for i = 1:3
                dist = dist + (obj.wayPoints(obj.actualPoint,i)-x(i))^2;
            end
            dist = sqrt(dist);
        end

        function obj = InterpolationTrayectory(obj, varargin)
            %INTERPOLATIONTRAYECTORY additional points between waypoints
            %
            obj.type = "Interpolation";
            obj.distributionOfPoints = "Discrete";
            % Change of number of input
            switch nargin
                case 2
                    numberOfInterPoints = varargin{1};
                otherwise
                    numberOfInterPoints = 4; % [m/s]
            end
            obj.trajectory = NaN(obj.numberOfPoints*(numberOfInterPoints+1) - numberOfInterPoints,6);
            obj.trajectory(1,:) = obj.wayPoints(1,:);

            initialTime = 1;
            for i = 2:obj.numberOfPoints
                % Initialization
                initialPoint = obj.wayPoints(i-1,:);
                finalPoint = obj.wayPoints(i,:);
                DifferenceVector = finalPoint - initialPoint;

                % creation of path
                t = linspace(0,1,numberOfInterPoints + 2);
                for j = 1:numberOfInterPoints + 1
                    obj.trajectory(j + initialTime,:) = initialPoint + t(j+1)*DifferenceVector;
                end
                initialTime = initialTime + numberOfInterPoints + 1;
            end
            obj.numberOfPoints = initialTime;
            obj.wayPoints = obj.trajectory;
        end
        %%*****************************************************************
        %% Continuous trajectory functions - velocity response 
        %%*****************************************************************
        function obj = LinearTrajectory(obj, paramTimeSims, varargin)
            %LINEARTRAJECTORY Linear trajectory constructor between waypoints
            %   paramTimeSims = [dt, nPoints]
            %
            obj.type = "Linear";
            obj.distributionOfPoints = "Continuous";
            % Change of number of input
            obj.trajectory = NaN(paramTimeSims(2),6);
            switch nargin
                case 3
                    Linear_Velocity = varargin{1};
                otherwise
                    Linear_Velocity = 1; % [m/s]
            end

            initialTime = 1;
            for i = 2:obj.numberOfPoints
                % Initialization
                initialPoint = obj.wayPoints(i-1,:);
                finalPoint = obj.wayPoints(i,:);
                DifferenceVector = finalPoint - initialPoint;

                distance = 0;
                for loop = 1:6
                    distance = distance + (finalPoint(loop)-initialPoint(loop))^2;
                end
                distance = sqrt(distance);
                EstimatedTime = distance/Linear_Velocity;
    
                % Creation of path
                nPoints = round(EstimatedTime / paramTimeSims(1));
                t = linspace(0,1,nPoints);
                for j = 1:nPoints
                    obj.trajectory(j + initialTime,:) = initialPoint + t(j)*DifferenceVector;
                end
                initialTime = initialTime + nPoints;
            end
            if((initialTime + 1) < paramTimeSims(2))
                remainsPoints = paramTimeSims(2) - initialTime;
                obj.trajectory(initialTime+1:end,:) = obj.trajectory(initialTime,:).*ones(remainsPoints,6);
            end
        end
    end
end

