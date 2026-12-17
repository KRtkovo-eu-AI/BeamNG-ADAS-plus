angular.module('beamng.apps')
.directive('adasConfigApp', [function () {
  return {
    templateUrl: '/ui/modules/apps/adas_config/app.html',
    replace: true,
    restrict: 'EA',
    scope: true,
    controller: ['$scope', function ($scope) {
      var vm = this;

      // Available systems definition
      vm.systems = [
        { key: 'fcm', label: 'Forward Collision Mitigation', installed: false, active: false },
        { key: 'rcm', label: 'Reverse Collision Mitigation', installed: false, active: false },
        { key: 'acc', label: 'Adaptive Cruise Control', installed: false, active: false },
        { key: 'lane_centering', label: 'Lane Centering Assist', installed: false, active: false },
        { key: 'obstacle_aeb', label: 'Obstacle AEB', installed: false, active: false },
        { key: 'autopilot', label: 'Autopilot', installed: false, active: false },
        { key: 'tsr', label: 'Traffic Sign Recognition', installed: false, active: false },
        { key: 'evasive_steering', label: 'Evasive Steering', installed: false, active: false },
        { key: 'auto_park', label: 'Auto Park Assist', installed: false, active: false },
        { key: 'auto_headlight', label: 'Auto Headlight Dimming', installed: false, active: false },
      ];

      vm.profiles = ['comfort', 'sport', 'eco', 'custom'];
      vm.driving_profile_name = 'comfort';
      vm.following_time = 1.0;
      vm.aeb_stage = 'SAFE';
      vm.acc_stop_go = 'cruise';
      vm.lane_color = 'grey';
      vm.hands_on = 'idle';
      vm.adas_package = 'none';

      vm.getProfileLabel = function (name) {
        var labels = { comfort: 'Comfort', sport: 'Sport', eco: 'Eco', custom: 'Custom' };
        return labels[name] || name;
      };

      vm.setProfile = function (name) {
        bngApi.engineLua('extensions.driver_assistance_angelo234.setDrivingProfile("' + name + '")');
      };

      vm.adjustSpeed = function (amt) {
        bngApi.engineLua('extensions.driver_assistance_angelo234.changeACCSpeed(' + amt + ')');
      };

      vm.adjustFollowingGap = function (amt) {
        bngApi.engineLua('extensions.driver_assistance_angelo234.changeACCFollowingDistance(' + amt + ')');
      };

      vm.toggle = function (key) {
        var cmdMap = {
          fcm: 'toggleFCMSystem',
          rcm: 'toggleRCMSystem',
          acc: 'toggleACCSystem',
          lane_centering: 'toggleLaneCenteringSystem',
          obstacle_aeb: 'toggleObstacleAEBSystem',
          autopilot: 'toggleAutopilotSystem',
          tsr: 'toggleTSRSystem',
          evasive_steering: 'toggleEvasiveSteering',
          auto_park: 'toggleAutoParkAssist',
          auto_headlight: 'toggleAutoHeadlightSystem',
        };
        var cmd = cmdMap[key];
        if (cmd) {
          bngApi.engineLua('extensions.driver_assistance_angelo234.' + cmd + '()');
        }
      };

      // Receive data from extension
      function onMessage(data) {
        $scope.$evalAsync(function () {
          try {
            var status = typeof data === 'string' ? JSON.parse(data) : data;

            vm.speed = status.speed || 0;
            vm.speed_limit = status.speed_limit;
            vm.acc_active = status.acc_active;
            vm.acc_set_speed = status.acc_set_speed;
            vm.acc_curve_limit = status.acc_curve_limit;
            vm.acc_ramped_speed = status.acc_ramped_speed;
            vm.lane_centering_active = status.lane_centering_active;
            vm.lane_offset = status.lane_offset;
            vm.on_road = status.on_road;
            vm.lane_width = status.lane_width;
            vm.auto_park_active = status.auto_park_active;
            vm.auto_park_status = status.auto_park_status;
            vm.auto_park_entry_mode = status.auto_park_entry_mode;
            vm.driving_profile_name = status.driving_profile_name || 'comfort';
            vm.following_time = status.following_time || 1.0;
            vm.aeb_stage = status.aeb_stage || 'SAFE';
            vm.blind_spot_left = !!status.blind_spot_left;
            vm.blind_spot_right = !!status.blind_spot_right;
            vm.acc_stop_go = status.acc_stop_go || 'cruise';
            vm.lane_color = status.lane_color || 'grey';
            vm.hands_on = status.hands_on || 'idle';
            vm.adas_package = status.adas_package || 'none';
            vm.hill_descent_active = !!status.hill_descent_active;
            vm.auto_hold_active = !!status.auto_hold_active;
            vm.cross_traffic_active = !!status.cross_traffic_active;

            // Update system states
            var sysMap = {
              fcm: status.fcm_active,
              rcm: status.rcm_active,
              acc: status.acc_active,
              lane_centering: status.lane_centering_active,
              obstacle_aeb: status.obstacle_aeb_active,
              autopilot: status.autopilot_active,
              tsr: status.tsr_active,
              evasive_steering: status.evasive_steering_active,
              auto_park: status.auto_park_active,
              auto_headlight: status.auto_headlight_active,
            };

            // Check which parts are installed (just check if the extension function exists)
            var partCheck = {
              fcm: status.fcm_active !== undefined,
              rcm: status.rcm_active !== undefined,
              acc: status.acc_active !== undefined,
              lane_centering: status.lane_centering_active !== undefined,
              obstacle_aeb: status.obstacle_aeb_active !== undefined,
              autopilot: status.autopilot_active !== undefined,
              tsr: status.tsr_active !== undefined,
              evasive_steering: status.evasive_steering_active !== undefined,
              auto_park: status.auto_park_active !== undefined,
              auto_headlight: true,
            };

            vm.systems.forEach(function (sys) {
              sys.installed = partCheck[sys.key] !== undefined;
              sys.active = sysMap[sys.key] || false;
            });
          } catch (e) {
            // Ignore parse errors
          }
        });
      }

      // Listen for extension messages
      var unbind = $scope.$on('messageFromEngine', function (event, data) {
        if (data) {
          // If the framework wraps it with source field, unwrap
          if (data.hasOwnProperty('source') && data.hasOwnProperty('data')) {
            onMessage(data.data);
          } else {
            // Direct data object
            onMessage(data);
          }
        }
      });

      // Also poll directly as fallback, but only once the extension actually
      // exposes the getter: calling a missing field from Lua spams FATAL
      // errors several times per second.
      var pollTimer = null;
      var probeTimer = setInterval(function () {
        bngApi.engineLua('(extensions.driver_assistance_angelo234 or {}).getADASStatus ~= nil', function (present) {
          if (present === true && !pollTimer) {
            clearInterval(probeTimer);
            probeTimer = null;
            pollTimer = setInterval(function () {
              bngApi.engineLua(
                'extensions.driver_assistance_angelo234.getADASStatus()',
                function (result) {
                  if (result) onMessage(result);
                }
              );
            }, 500);
            // Initial load
            bngApi.engineLua(
              'extensions.driver_assistance_angelo234.getADASStatus()',
              function (result) {
                if (result) onMessage(result);
              }
            );
          }
        });
      }, 1000);

      $scope.$on('$destroy', function () {
        if (probeTimer) clearInterval(probeTimer);
        if (pollTimer) clearInterval(pollTimer);
        if (typeof unbind === 'function') unbind();
      });
    }],
    controllerAs: 'vm'
  };
}]);
