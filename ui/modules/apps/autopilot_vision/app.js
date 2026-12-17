angular.module('beamng.apps').directive('autopilotVisionApp', [function () {
  return {
    templateUrl: '/ui/modules/apps/autopilot_vision/app.html',
    replace: true,
    restrict: 'EA',
    scope: true,
    controller: ['$scope', '$element', function ($scope, $element) {
      var canvas = $element.find('canvas')[0];
      var ctx = canvas.getContext('2d');
      var W = 800, H = 450;
      // One pinhole camera for the asphalt, markings, cars and pedestrians.
      // Tuned to the reference's low horizon, large near-car roadway and
      // rear-above view (ego rear edge reaches the bottom of a 16:9 canvas).
      var BACK = 34, FOCAL = 1150, CAMERA_HEIGHT = 11.4, HORIZON = 38;
      var state = {};
      var vehicleAssetPath = '/ui/modules/apps/autopilot_vision/assets/';
      function loadVehicleImage(filename) {
        var image = new Image();
        image.src = vehicleAssetPath + filename;
        return image;
      }
      var vehicleImages = {
        base: loadVehicleImage('fsd_white_sedan_transparent.png'),
        rearLights: loadVehicleImage('fsd_svetla_rozsvicena.png'),
        frontLights: loadVehicleImage('fsd_svetla_rozsvicena_predni.png'),
        body: loadVehicleImage('fsd_sedan_body.png')
      };
      var egoBodyTintCanvas = null, egoBodyTintContext = null, egoBodyTintKey = null;
      var roadData = {roads: [], count: 0, total: 0, error: null};
      var oldPose = null, newPose = null, poseReceivedAt = 0, poseInterval = 110;
      var oldCars = {}, newCars = {};
      var view = { width: 0, height: 0, dpr: 1 };
      var raf = null, lastDraw = 0, disposed = false;
      var roadTimer = null, probeTimer = null, statusTimer = null, resizeObserver = null;
      var vehicleRectTimer = null, lastVehicleRect = '', lastVehicleRectSentAt = 0;
      var statusPollInFlight = false, statusPollSeq = 0, statusPollTimeout = null;
      var lastMessageAt = 0;
      var trafficRenderer = null, trafficRendererLoading = false, trafficRendererFailed = false;

      function attachTrafficRenderer(factory) {
        if (disposed || trafficRenderer || typeof factory !== 'function') return;
        try {
          trafficRenderer = factory({width: W, height: H, back: BACK,
            focalLength: FOCAL, cameraHeight: CAMERA_HEIGHT, horizon: HORIZON});
          trafficRendererFailed = !trafficRenderer || typeof trafficRenderer.render !== 'function';
          if (trafficRendererFailed) trafficRenderer = null;
        } catch (e) {
          trafficRendererFailed = true;
          if (window.console && window.console.warn) {
            window.console.warn('Autopilot Vision could not create its 3D traffic renderer', e);
          }
        }
      }
      function ensureTrafficRenderer() {
        if (disposed || trafficRenderer || trafficRendererLoading || trafficRendererFailed) return;
        if (typeof window.ADASTrafficRendererFactory === 'function') {
          attachTrafficRenderer(window.ADASTrafficRendererFactory);
          return;
        }
        // Traffic models are software-projected from the local GLB into Canvas2D;
        // do not gate them on WebGL, which BeamNG's embedded CEF may disable.
        var moduleHost = document.head || document.documentElement;
        if (!moduleHost || !document.createElement) return;
        trafficRendererLoading = true;
        var script = document.createElement('script');
        script.type = 'module';
        script.src = '/ui/modules/apps/autopilot_vision/traffic3d.js?v=vehicle-kinds-1';
        script.onload = function () {
          trafficRendererLoading = false;
          attachTrafficRenderer(window.ADASTrafficRendererFactory);
        };
        script.onerror = function () {
          trafficRendererLoading = false;
          trafficRendererFailed = true;
          if (window.console && window.console.error) {
            window.console.error('Autopilot Vision failed to load its local 3D traffic renderer');
          }
        };
        moduleHost.appendChild(script);
      }

      function valid(n) { return typeof n === 'number' && isFinite(n); }
      function clamp(n, lo, hi) { return Math.max(lo, Math.min(hi, n)); }
      function point(x, y, z) {
        var depth = BACK + y;
        if (depth < 1) return null;
        var scale = FOCAL / depth;
        return { x: W * 0.5 + x * scale, y: HORIZON + (CAMERA_HEIGHT - (z || 0)) * scale, s: scale };
      }
      function local(world, pose) {
        var dx = world.x - pose.x, dy = world.y - pose.y;
        return { x: dx * pose.rx + dy * pose.ry, y: dx * pose.fx + dy * pose.fy };
      }
      function world(rel, pose) {
        return { x: pose.x + pose.rx * rel.x + pose.fx * rel.y,
          y: pose.y + pose.ry * rel.x + pose.fy * rel.y };
      }
      function normalizedPose(p) {
        if (!p || !valid(p.x) || !valid(p.y) || !valid(p.fx) || !valid(p.fy)) return null;
        var len = Math.sqrt(p.fx * p.fx + p.fy * p.fy) || 1;
        return { x: p.x, y: p.y, fx: p.fx / len, fy: p.fy / len,
          z: valid(p.z) ? p.z : 0, gz: valid(p.gz) ? p.gz : 0,
          rx: p.fy / len, ry: -p.fx / len };
      }
      function displayPose(now) {
        if (!newPose) return { x: 0, y: 0, z: 0, gz: 0, fx: 0, fy: 1, rx: 1, ry: 0, alpha: 1 };
        if (!oldPose) {
          return { x: newPose.x, y: newPose.y, z: newPose.z, gz: newPose.gz,
            fx: newPose.fx, fy: newPose.fy,
            rx: newPose.rx, ry: newPose.ry, alpha: 1 };
        }
        // One-sample interpolation delay removes 10 Hz jumps without ever
        // caching map links in a stale ego-relative coordinate frame.
        var t = clamp((now - poseReceivedAt) / poseInterval, 0, 1);
        var fx = oldPose.fx + (newPose.fx - oldPose.fx) * t;
        var fy = oldPose.fy + (newPose.fy - oldPose.fy) * t;
        var norm = Math.sqrt(fx * fx + fy * fy) || 1;
        fx /= norm; fy /= norm;
        return { x: oldPose.x + (newPose.x - oldPose.x) * t,
          y: oldPose.y + (newPose.y - oldPose.y) * t,
          z: oldPose.z + (newPose.z - oldPose.z) * t,
          gz: oldPose.gz + (newPose.gz - oldPose.gz) * t,
          fx: fx, fy: fy, rx: fy, ry: -fx, alpha: t };
      }
      function polygon(pts, fill) {
        if (!pts || pts.length < 3) return;
        ctx.fillStyle = fill;
        ctx.beginPath();
        ctx.moveTo(pts[0].x, pts[0].y);
        for (var i = 1; i < pts.length; i++) ctx.lineTo(pts[i].x, pts[i].y);
        ctx.closePath(); ctx.fill();
      }
      function gradient(stops) {
        var g = ctx.createLinearGradient(0, 0, 0, H);
        for (var i = 0; i < stops.length; i++) g.addColorStop(stops[i][0], stops[i][1]);
        return g;
      }

      function clipRoad(a, b) {
        // Clip the centreline before projection, so a link behind the camera
        // cannot turn into an enormous quad spanning the entire screen.
        var near = -9, far = 170;
        var dy = b.y - a.y;
        if (Math.abs(dy) < 1e-6) return (a.y < near || a.y > far) ? null : [a, b];
        if (Math.max(a.y, b.y) < near || Math.min(a.y, b.y) > far) return null;
        var first = dy > 0 ? Math.max(0, (near - a.y) / dy)
          : Math.max(0, (far - a.y) / dy);
        var last = dy > 0 ? Math.min(1, (far - a.y) / dy)
          : Math.min(1, (near - a.y) / dy);
        if (first > last) return null;
        function at(t) { return { x: a.x + (b.x - a.x) * t,
          y: a.y + dy * t, z: (a.z || 0) + ((b.z || 0) - (a.z || 0)) * t,
          r: a.r + (b.r - a.r) * t }; }
        return [at(first), at(last)];
      }
      function samplePath(path, x, y) {
        if (!path || path.length === 0) return null;
        var best = null;
        for (var i = 1; i < path.length; i++) {
          var a = path[i - 1], b = path[i];
          var dx = b.x - a.x, dy = b.y - a.y;
          var lenSq = dx * dx + dy * dy;
          var t = lenSq > 1e-8 ? clamp(((x - a.x) * dx + (y - a.y) * dy) / lenSq, 0, 1) : 0;
          var px = a.x + dx * t, py = a.y + dy * t;
          var ox = x - px, oy = y - py, distanceSq = ox * ox + oy * oy;
          if (!best || distanceSq < best.distanceSq) {
            var len = Math.sqrt(lenSq);
            best = {x: px, y: py,
              z: (a.z || 0) + ((b.z || 0) - (a.z || 0)) * t,
              distance: Math.sqrt(distanceSq), distanceSq: distanceSq,
              dx: len > 1e-6 ? dx / len : 0, dy: len > 1e-6 ? dy / len : 0};
          }
        }
        if (best) return best;
        var p = path[0], px0 = x - p.x, py0 = y - p.y;
        return {x: p.x, y: p.y, z: p.z || 0,
          distance: Math.sqrt(px0 * px0 + py0 * py0), dx: 0, dy: 0};
      }
      function roadLevelMatches(z, x, y, reference) {
        var sample = samplePath(reference, x, y);
        if (sample && sample.distance <= 35) {
          return Math.abs(z - sample.z) <= 3 + Math.min(1.5, sample.distance * 0.05);
        }
        var distance = Math.sqrt(x * x + y * y);
        var tolerance = 3.5 + Math.min(4.5, distance * 0.025);
        return Math.abs(z) <= tolerance;
      }
      function fixtureDirectionMatches(dirx, diry, x, y, pose, reference) {
        if (!valid(dirx) || !valid(diry)) return true;
        var sample = samplePath(reference, x, y);
        var hx = sample && sample.distance <= 35 ? sample.dx : pose.fx;
        var hy = sample && sample.distance <= 35 ? sample.dy : pose.fy;
        var hl = Math.sqrt(hx * hx + hy * hy), dl = Math.sqrt(dirx * dirx + diry * diry);
        return hl < 1e-6 || dl < 1e-6 || (hx * dirx + hy * diry) / (hl * dl) >= 0.3;
      }
      // Road centreline curvature: the same uniform Catmull-Rom subdivision
      // the Lane Centering debug app receives from Lua, applied here to
      // chained map links so roads render as continuous curves instead of
      // isolated straight quads per graph link.
      function catmullRomValue(c0, c1, c2, c3, t) {
        var t2 = t * t, t3 = t2 * t;
        return 0.5 * ((2 * c1) + (-c0 + c2) * t
          + (2 * c0 - 5 * c1 + 4 * c2 - c3) * t2
          + (-c0 + 3 * c1 - 3 * c2 + c3) * t3);
      }
      function catmullRomPoint(p0, p1, p2, p3, t) {
        function field(name, fallback) {
          if (valid(p0[name]) && valid(p1[name]) && valid(p2[name]) && valid(p3[name])) {
            return catmullRomValue(p0[name], p1[name], p2[name], p3[name], t);
          }
          return valid(p1[name]) ? p1[name] : fallback;
        }
        return {x: field('x', 0), y: field('y', 0), z: field('z', 0), r: field('r', 3.5)};
      }
      function smoothPathPoints(path, subdivisions) {
        if (!path || path.length < 2) return path || [];
        var out = [path[0]];
        for (var i = 0; i < path.length - 1; i++) {
          var p0 = path[Math.max(0, i - 1)], p1 = path[i];
          var p2 = path[i + 1], p3 = path[Math.min(path.length - 1, i + 2)];
          for (var step = 1; step <= subdivisions; step++) {
            out.push(catmullRomPoint(p0, p1, p2, p3, step / subdivisions));
          }
        }
        return out;
      }
      function buildRoadAdjacency(links) {
        var adjacency = {};
        function add(node, link, endName) {
          if (node == null) return;
          var key = String(node);
          if (!adjacency[key]) adjacency[key] = [];
          adjacency[key].push({link: link, end: endName});
        }
        for (var i = 0; i < links.length; i++) {
          add(links[i].n1, links[i], 'a');
          add(links[i].n2, links[i], 'b');
        }
        return adjacency;
      }
      // Far endpoint of the straightest continuation of this link at one end
      // (through-road at junctions), or null when there is none.
      function roadContinuationFar(link, atB, adjacency) {
        var node = atB ? link.n2 : link.n1;
        if (node == null || !adjacency) return null;
        var here = atB ? link.bOrig : link.aOrig;
        var dirx = link.bOrig.x - link.aOrig.x, diry = link.bOrig.y - link.aOrig.y;
        var len = Math.sqrt(dirx * dirx + diry * diry);
        if (len < 1e-6) return null;
        dirx /= len; diry /= len;
        var entries = adjacency[String(node)] || [], best = null, bestScore = 0.2;
        for (var i = 0; i < entries.length; i++) {
          var entry = entries[i];
          if (entry.link === link) continue;
          var far = entry.end === 'a' ? entry.link.bOrig : entry.link.aOrig;
          if (!far) continue;
          var vx = here.x - far.x, vy = here.y - far.y;
          var vlen = Math.sqrt(vx * vx + vy * vy);
          if (vlen < 1e-6) continue;
          var score = (vx / vlen) * dirx + (vy / vlen) * diry;
          if (score > bestScore) { bestScore = score; best = far; }
        }
        return best;
      }
      function roadSegmentSamples(link, adjacency) {
        var a = link.aOrig, b = link.bOrig;
        var dx = b.x - a.x, dy = b.y - a.y;
        var len = Math.sqrt(dx * dx + dy * dy);
        if (len < 0.001) return [a, b];
        var subdivisions = clamp(Math.ceil(len / 4), 1, 6);
        var dirx = dx / len, diry = dy / len;
        var p0 = roadContinuationFar(link, false, adjacency)
          || {x: a.x - dirx * len, y: a.y - diry * len, z: a.z, r: a.r};
        var p3 = roadContinuationFar(link, true, adjacency)
          || {x: b.x + dirx * len, y: b.y + diry * len, z: b.z, r: b.r};
        var samples = [];
        for (var step = 0; step <= subdivisions; step++) {
          samples.push(catmullRomPoint(p0, a, b, p3, step / subdivisions));
        }
        return samples;
      }
      function clipRoadSamples(samples) {
        var near = -9, far = 170, out = [];
        function push(p) {
          var last = out[out.length - 1];
          if (!last || Math.abs(p.x - last.x) > 1e-4 || Math.abs(p.y - last.y) > 1e-4) out.push(p);
        }
        function at(p, q, t) {
          return {x: p.x + (q.x - p.x) * t, y: p.y + (q.y - p.y) * t,
            z: (p.z || 0) + ((q.z || 0) - (p.z || 0)) * t,
            r: (p.r || 3.5) + ((q.r || 3.5) - (p.r || 3.5)) * t};
        }
        for (var i = 0; i < samples.length - 1; i++) {
          var a = samples[i], b = samples[i + 1], dy = b.y - a.y;
          if (Math.abs(dy) < 1e-6) {
            if (a.y >= near && a.y <= far) { push(a); push(b); }
            continue;
          }
          var tNear = (near - a.y) / dy, tFar = (far - a.y) / dy;
          var lo = Math.max(0, Math.min(tNear, tFar));
          var hi = Math.min(1, Math.max(tNear, tFar));
          if (lo > hi) continue;
          push(at(a, b, lo)); push(at(a, b, hi));
        }
        return out;
      }
      function prepareRoads(roads, pose, reference) {
        var visible = [], links = [];
        if (!roads) return visible;
        for (var i = 0; i < roads.length; i++) {
          var link = roads[i];
          if (!valid(link.x1) || !valid(link.y1) || !valid(link.x2) || !valid(link.y2)) continue;
          var a = local({x: link.x1, y: link.y1}, pose);
          var b = local({x: link.x2, y: link.y2}, pose);
          a.r = clamp(link.r1 || 3.5, 1.5, 18);
          b.r = clamp(link.r2 || 3.5, 1.5, 18);
          a.z = valid(link.z1) && valid(pose.gz) ? link.z1 - pose.gz : 0;
          b.z = valid(link.z2) && valid(pose.gz) ? link.z2 - pose.gz : 0;
          var midX = (a.x + b.x) * 0.5, midY = (a.y + b.y) * 0.5;
          var midZ = (a.z + b.z) * 0.5;
          if (!roadLevelMatches(midZ, midX, midY, reference)) continue;
          links.push({aOrig: a, bOrig: b, n1: link.n1, n2: link.n2,
            id: link.id, d1: link.d1 || 0, d2: link.d2 || 0,
            drive: link.drivability, lanes: link.lanes,
            inFirst: link.inFirst, oneWay: link.oneWay});
        }
        var adjacency = buildRoadAdjacency(links);
        for (var j = 0; j < links.length; j++) {
          var item = links[j];
          var samples = clipRoadSamples(roadSegmentSamples(item, adjacency));
          if (samples.length < 2) continue;
          var a = samples[0], b = samples[samples.length - 1];
          var minX = Infinity, maxX = -Infinity, minY = Infinity, maxY = -Infinity, maxR = 0;
          var offScreen = true;
          for (var k = 0; k < samples.length; k++) {
            var p = point(samples[k].x, samples[k].y, samples[k].z);
            if (!p) continue;
            offScreen = false;
            minX = Math.min(minX, p.x); maxX = Math.max(maxX, p.x);
            minY = Math.min(minY, p.y); maxY = Math.max(maxY, p.y);
            maxR = Math.max(maxR, (samples[k].r || 3.5) * p.s);
          }
          if (offScreen) continue;
          if (maxX + maxR < -35 || minX - maxR > W + 35) continue;
          if (minY - maxR > H + 30 || maxY + maxR < -35) continue;
          var dx = b.x - a.x, dy = b.y - a.y;
          var length = Math.sqrt(dx * dx + dy * dy);
          if (length < 0.001) continue;
          var depth = 0;
          for (var s2 = 0; s2 < samples.length; s2++) depth += samples[s2].y;
          visible.push({a: a, b: b, samples: samples, nx: dy / length, ny: -dx / length,
            depth: depth / samples.length, id: item.id,
            d1: item.d1, d2: item.d2, drive: item.drive,
            n1: item.n1, n2: item.n2, lanes: item.lanes,
            inFirst: item.inFirst, oneWay: item.oneWay,
            originA: item.aOrig, originB: item.bOrig});
        }
        // Draw the map far-to-near. The spatial index deliberately returns a
        // stable graph order, not a visibility order; without this, a side
        // street could paint over the near edge of the road in front of it.
        visible.sort(function(a, b) {
          return b.depth - a.depth || (String(a.id) < String(b.id) ? -1 : 1);
        });
        return visible;
      }
      function roadShape(s, extra, fill) {
        if (s.samples && s.samples.length >= 2) {
          var left = [], right = [];
          for (var i = 0; i < s.samples.length; i++) {
            var c = s.samples[i];
            var prev = s.samples[Math.max(0, i - 1)];
            var next = s.samples[Math.min(s.samples.length - 1, i + 1)];
            var tx = next.x - prev.x, ty = next.y - prev.y;
            var tl = Math.sqrt(tx * tx + ty * ty) || 1;
            var nx = ty / tl, ny = -tx / tl;
            var rad = (c.r || 3.5) + extra;
            var pl = point(c.x - nx * rad, c.y - ny * rad, c.z);
            var pr = point(c.x + nx * rad, c.y + ny * rad, c.z);
            if (pl && pr) { left.push(pl); right.push(pr); }
          }
          if (left.length >= 2) polygon(left.concat(right.reverse()), fill);
        } else {
          var ra = s.a.r + extra, rb = s.b.r + extra;
          var p1 = point(s.a.x - s.nx * ra, s.a.y - s.ny * ra, s.a.z);
          var p2 = point(s.a.x + s.nx * ra, s.a.y + s.ny * ra, s.a.z);
          var p3 = point(s.b.x + s.nx * rb, s.b.y + s.ny * rb, s.b.z);
          var p4 = point(s.b.x - s.nx * rb, s.b.y - s.ny * rb, s.b.z);
          if (p1 && p2 && p3 && p4) polygon([p1, p2, p3, p4], fill);
        }
        // Ground-plane circles connect links at a junction. Draw the border
        // pass for EVERY road first, then the asphalt pass for EVERY road:
        // internal borders disappear instead of forming a white graph grid.
        var ends = [s.a, s.b];
        for (var i = 0; i < 2; i++) {
          var c = ends[i], pc = point(c.x, c.y, c.z);
          var forward = point(c.x, c.y + Math.min(c.r + extra, 6), c.z);
          if (!pc || !forward) continue;
          var ry = Math.abs(pc.y - forward.y);
          if (ry < 0.3) continue;
          ctx.beginPath();
          ctx.ellipse(pc.x, pc.y, pc.s * (c.r + extra), ry, 0, 0, Math.PI * 2);
          ctx.fill();
        }
      }
      function drawNetwork(prepared) {
        var sidewalk = gradient([[0, '#191a1b'], [0.55, '#242527'], [1, '#303234']]);
        var curb = gradient([[0, '#1d1e20'], [0.55, '#303235'], [1, '#3c3e41']]);
        var asphalt = gradient([[0, '#151617'], [0.55, '#1e2022'], [1, '#282a2d']]);
        for (var pass = 0; pass < 3; pass++) {
          var extra = pass === 0 ? 1.9 : (pass === 1 ? 0.38 : 0);
          var fill = pass === 0 ? sidewalk : (pass === 1 ? curb : asphalt);
          for (var i = 0; i < prepared.length; i++) {
            ctx.globalAlpha = prepared[i].drive != null && prepared[i].drive < 0.25 ? 0.68 : 1;
            roadShape(prepared[i], extra, fill);
          }
        }
        ctx.globalAlpha = 1;
      }
      function pathLocal(worldPoints, pose) {
        var out = [];
        if (!worldPoints) return out;
        for (var i = 0; i < worldPoints.length; i++) {
          var p = worldPoints[i];
          if (p && valid(p.x) && valid(p.y)) {
            var q = local(p, pose);
            q.z = valid(p.z) ? p.z - (valid(pose.gz) ? pose.gz : 0) : 0;
            out.push(q);
          }
        }
        return out;
      }
      function nearestRoadPath(roads) {
        var best = null, bestScore = Infinity;
        for (var i = 0; i < roads.length; i++) {
          var a = roads[i].a, b = roads[i].b;
          var dx = b.x - a.x, dy = b.y - a.y;
          var l2 = dx * dx + dy * dy;
          if (l2 < 4) continue;
          var t = clamp((-a.x * dx - a.y * dy) / l2, 0, 1);
          var cx = a.x + dx * t, cy = a.y + dy * t;
          var heading = Math.abs(dy) / Math.sqrt(l2);
          var score = cx * cx + cy * cy + (1 - heading) * 80;
          if (score < bestScore && cy > -12 && cy < 20) {
            best = { a: a, b: b }; bestScore = score;
          }
        }
        if (!best) return [];
        var a = best.a, b = best.b;
        if (a.y > b.y) { var tmp = a; a = b; b = tmp; }
        var dirx = b.x - a.x, diry = b.y - a.y;
        var len = Math.sqrt(dirx * dirx + diry * diry) || 1;
        dirx /= len; diry /= len;
        return [{x: a.x - dirx * 15, y: a.y - diry * 15, z: a.z || 0},
          {x: b.x + dirx * 100, y: b.y + diry * 100, z: b.z || 0}];
      }
      function offsetPoint(path, i, dist) {
        var prev = path[Math.max(0, i - 1)], next = path[Math.min(path.length - 1, i + 1)];
        var dx = next.x - prev.x, dy = next.y - prev.y;
        var len = Math.sqrt(dx * dx + dy * dy) || 1;
        return {x: path[i].x + dy / len * dist,
          y: path[i].y - dx / len * dist, z: path[i].z || 0};
      }
      function routeBand(path, width) {
        if (!path || path.length < 2) return;
        var left = [], right = [], half = clamp(width * 0.26, 0.75, 1.05);
        var first = null;
        for (var i = 0; i < path.length; i++) {
          var p = path[i];
          if (p.y < 2.1 || p.y > 120) continue;
          var a = offsetPoint(path, i, -half), b = offsetPoint(path, i, half);
          var pa = point(a.x, a.y, a.z + 0.02), pb = point(b.x, b.y, b.z + 0.02);
          if (pa && pb) { left.push(pa); right.push(pb); if (!first) first = p; }
        }
        if (left.length < 2) return;
        var fill = gradient([[0, 'rgba(17,60,139,0.18)'],
          [0.52, 'rgba(15,76,165,0.55)'], [1, 'rgba(21,92,197,0.84)']]);
        polygon(left.concat(right.reverse()), fill);

        // Chevron paint is confined to the first ~25 m, as in the mockup.
        var walked = 0, nextMark = 4, startIndex = 0;
        for (var si = 0; si < path.length; si++) {
          if (path[si].y >= 2.1) { startIndex = si; break; }
        }
        ctx.lineJoin = 'round';
        for (var j = startIndex + 1; j < path.length && nextMark < 27; j++) {
          var p0 = path[j - 1], p1 = path[j];
          var vx = p1.x - p0.x, vy = p1.y - p0.y;
          var length = Math.sqrt(vx * vx + vy * vy);
          if (length < 0.01) continue;
          while (walked + length >= nextMark && nextMark < 27) {
            var t = (nextMark - walked) / length;
            var x = p0.x + vx * t, y = p0.y + vy * t;
            if (y > 3 && y < 30) {
              var fx = vx / length, fy = vy / length, rx = fy, ry = -fx;
              var z = (p0.z || 0) + ((p1.z || 0) - (p0.z || 0)) * t;
              var tip = point(x + fx * 0.42, y + fy * 0.42, z + 0.04);
              var l = point(x - fx * 0.28 - rx * half * 0.76,
                y - fy * 0.28 - ry * half * 0.76, z + 0.04);
              var r = point(x - fx * 0.28 + rx * half * 0.76,
                y - fy * 0.28 + ry * half * 0.76, z + 0.04);
              if (tip && l && r) {
                ctx.strokeStyle = 'rgba(40,135,253,0.86)';
                ctx.lineWidth = clamp(tip.s * 0.14, 2, 7);
                ctx.beginPath(); ctx.moveTo(l.x, l.y);
                ctx.lineTo(tip.x, tip.y); ctx.lineTo(r.x, r.y); ctx.stroke();
              }
            }
            nextMark += 2.8;
          }
          walked += length;
        }
        ctx.lineJoin = 'miter';
      }
      function intersectionZones(prepared, lane) {
        var zones = [], seen = {};
        for (var i = 0; i < prepared.length; i++) {
          var s = prepared[i];
          var ends = [[s.a, s.d1], [s.b, s.d2]];
          for (var j = 0; j < 2; j++) {
            var p = ends[j][0];
            if (ends[j][1] < 3 || p.y < 4 || p.y > 100) continue;
            var key = Math.round(p.x / 2) + ':' + Math.round(p.y / 2);
            if (seen[key]) continue;
            seen[key] = true;
            // Only interrupt markings where this node lies on OUR lane.
            var near = false;
            for (var k = 1; k < lane.length; k++) {
              var a = lane[k - 1], b = lane[k], dx = b.x - a.x, dy = b.y - a.y;
              var l2 = dx * dx + dy * dy;
              var t = l2 > 0 ? clamp(((p.x - a.x) * dx + (p.y - a.y) * dy) / l2, 0, 1) : 0;
              var off = Math.sqrt(Math.pow(p.x - a.x - t * dx, 2) + Math.pow(p.y - a.y - t * dy, 2));
              if (off < Math.min(p.r + 2, 11)) { near = true; break; }
            }
            if (near) zones.push({y: p.y, r: clamp(p.r * 0.9, 3, 9)});
          }
        }
        return zones;
      }
      function insideJunction(y, zones) {
        for (var i = 0; i < zones.length; i++) {
          if (Math.abs(zones[i].y - y) < zones[i].r) return true;
        }
        return false;
      }
      function stripe(path, offset, color, widthM, dashed, zones) {
        if (!path || path.length < 2) return;
        ctx.lineCap = 'round';
        var travelled = 0;
        for (var i = 1; i < path.length; i++) {
          var a = offsetPoint(path, i - 1, offset), b = offsetPoint(path, i, offset);
          var dx = b.x - a.x, dy = b.y - a.y;
          var len = Math.sqrt(dx * dx + dy * dy);
          if (len < 0.05) continue;
          var step = dashed ? 0.7 : 2.0;
          for (var d = 0; d < len; d += step) {
            var t = d / len, t2 = Math.min(1, (d + step) / len);
            var midY = a.y + dy * (t + t2) * 0.5;
            if (midY < -8 || midY > 125 || insideJunction(midY, zones)) continue;
            var cycle = (travelled + d) % 6.8;
            if (dashed && cycle > 3.3) continue;
            var z1 = (a.z || 0) + ((b.z || 0) - (a.z || 0)) * t;
            var z2 = (a.z || 0) + ((b.z || 0) - (a.z || 0)) * t2;
            var p1 = point(a.x + dx * t, a.y + dy * t, z1 + 0.035);
            var p2 = point(a.x + dx * t2, a.y + dy * t2, z2 + 0.035);
            if (!p1 || !p2) continue;
            ctx.lineWidth = clamp((p1.s + p2.s) * 0.5 * widthM, 0.6, 4.8);
            ctx.strokeStyle = color;
            ctx.beginPath(); ctx.moveTo(p1.x, p1.y); ctx.lineTo(p2.x, p2.y); ctx.stroke();
          }
          travelled += len;
        }
        ctx.lineCap = 'butt';
      }
      // Per-segment lane markings from the BeamNG lane string ('++--' etc.),
      // oriented to the drawn a -> b curve. Edge lines are solid white, same
      // direction lanes are separated by a dashed white line, and opposing
      // directions by a double yellow line. BeamNG has no per-lane turn
      // restrictions, so arrows at a junction are inferred from the outgoing
      // edges (like the editor aiViz arrows) and painted in each incoming lane.
      var MARK_WHITE = 'rgba(236,238,240,0.94)';
      var MARK_YELLOW = 'rgba(232,184,74,0.96)';
      var MARK_ARROW = 'rgba(246,248,250,0.97)';
      function orientedLaneString(s) {
        if (!s || typeof s.lanes !== 'string' || !s.lanes.length) return null;
        var lanes = s.lanes;
        if (s.inFirst === false) {
          var flipped = '';
          for (var i = lanes.length - 1; i >= 0; i--) {
            var c = lanes.charAt(i);
            flipped += c === '+' ? '-' : (c === '-' ? '+' : c);
          }
          lanes = flipped;
        }
        return lanes;
      }
      function halfRoad(frame) {
        return Math.max(1.55, (frame.r || 3.5) - 0.22);
      }
      function boundaryOffsetAt(frame, boundary, count) {
        return (boundary / count - 0.5) * 2 * halfRoad(frame);
      }
      function laneOffsetAt(frame, index, count) {
        return ((index + 0.5) / count - 0.5) * 2 * halfRoad(frame);
      }
      function sampleFrames(samples) {
        var frames = [];
        for (var i = 0; i < samples.length; i++) {
          var c = samples[i];
          var prev = samples[Math.max(0, i - 1)];
          var next = samples[Math.min(samples.length - 1, i + 1)];
          var tx = next.x - prev.x, ty = next.y - prev.y;
          var tl = Math.sqrt(tx * tx + ty * ty) || 1;
          frames.push({x: c.x, y: c.y, z: c.z || 0, r: c.r || 3.5,
            tx: tx / tl, ty: ty / tl, nx: ty / tl, ny: -tx / tl});
        }
        return frames;
      }
      function sampleCumulative(frames) {
        var cum = [0];
        for (var i = 1; i < frames.length; i++) {
          var dx = frames[i].x - frames[i - 1].x, dy = frames[i].y - frames[i - 1].y;
          cum.push(cum[i - 1] + Math.sqrt(dx * dx + dy * dy));
        }
        return cum;
      }
      function blendDir(ax, ay, bx, by, t) {
        var x = ax + (bx - ax) * t, y = ay + (by - ay) * t;
        var len = Math.sqrt(x * x + y * y) || 1;
        return {x: x / len, y: y / len};
      }
      function sampleFrameAtArc(frames, cum, arc) {
        if (!frames.length) return null;
        arc = clamp(arc, 0, cum[cum.length - 1] || 0);
        var seg = frames.length - 1;
        for (var i = 1; i < frames.length; i++) {
          if (arc <= cum[i] || i === frames.length - 1) { seg = i; break; }
        }
        if (seg === 0) return frames[0];
        var a = frames[seg - 1], b = frames[seg];
        var segLen = cum[seg] - cum[seg - 1];
        var t = segLen > 1e-6 ? clamp((arc - cum[seg - 1]) / segLen, 0, 1) : 0;
        var tangent = blendDir(a.tx, a.ty, b.tx, b.ty, t);
        var normal = blendDir(a.nx, a.ny, b.nx, b.ny, t);
        if (tangent.x * normal.y - tangent.y * normal.x > 0) {
          normal = {x: tangent.y, y: -tangent.x};
        }
        return {x: a.x + (b.x - a.x) * t, y: a.y + (b.y - a.y) * t,
          z: a.z + (b.z - a.z) * t, r: a.r + (b.r - a.r) * t,
          tx: tangent.x, ty: tangent.y, nx: normal.x, ny: normal.y};
      }
      function closestArc(frames, cum, target) {
        if (!target || !frames || frames.length < 2) return null;
        var bestArc = null, bestD = 9;
        for (var i = 1; i < frames.length; i++) {
          var a = frames[i - 1], b = frames[i];
          var vx = b.x - a.x, vy = b.y - a.y;
          var lenSq = vx * vx + vy * vy;
          var t = lenSq > 1e-8 ? clamp(((target.x - a.x) * vx + (target.y - a.y) * vy) / lenSq, 0, 1) : 0;
          var dx = target.x - (a.x + vx * t), dy = target.y - (a.y + vy * t);
          var dist = dx * dx + dy * dy;
          if (dist < bestD) {
            bestD = dist;
            bestArc = cum[i - 1] + (cum[i] - cum[i - 1]) * t;
          }
        }
        return bestArc;
      }
      function inMarkingGap(arc, gaps) {
        for (var i = 0; i < gaps.length; i++) {
          if (Math.abs(arc - gaps[i].arc) < gaps[i].radius) return true;
        }
        return false;
      }
      function paintCurve(frames, cum, offsetAt, color, dashed, gaps) {
        var total = cum[cum.length - 1] || 0;
        if (total < 1.5) return;
        var step = 1.35, dashOn = 3.15, period = 6.5;
        var run = [], runWidth = 0;
        function flush() {
          if (run.length >= 2) {
            ctx.strokeStyle = color;
            ctx.lineCap = 'round';
            ctx.lineJoin = 'round';
            ctx.lineWidth = runWidth;
            ctx.beginPath();
            ctx.moveTo(run[0].x, run[0].y);
            for (var i = 1; i < run.length; i++) ctx.lineTo(run[i].x, run[i].y);
            ctx.stroke();
          }
          run = [];
          runWidth = 0;
        }
        for (var arc = 0; arc <= total + 0.001; arc += step) {
          var along = Math.min(arc, total);
          var onDash = !dashed || ((along % period) <= dashOn);
          if (!onDash || inMarkingGap(along, gaps)) { flush(); continue; }
          var fr = sampleFrameAtArc(frames, cum, along);
          if (!fr || fr.y < -8 || fr.y > 150) { flush(); continue; }
          var off = offsetAt(fr);
          var p = point(fr.x + fr.nx * off, fr.y + fr.ny * off, fr.z + 0.045);
          if (!p) { flush(); continue; }
          var width = clamp(p.s * 0.17, 1.2, 5.4);
          if (run.length && Math.abs(runWidth - width) > 1.5) flush();
          runWidth = run.length ? runWidth * 0.6 + width * 0.4 : width;
          run.push(p);
        }
        flush();
        ctx.lineCap = 'butt';
        ctx.lineJoin = 'miter';
      }
      function drawPaintArrow(cx, cy, z, dirx, diry, kind) {
        var len = Math.sqrt(dirx * dirx + diry * diry);
        if (len < 1e-6) return;
        dirx /= len; diry /= len;
        var lx = -diry, ly = dirx;
        var shape = kind === 'left'
          ? [[-1.2, 0], [0.15, 0], [0.5, 0.5], [0.72, 1.25]]
          : kind === 'right'
            ? [[-1.2, 0], [0.15, 0], [0.5, -0.5], [0.72, -1.25]]
            : [[-1.3, 0], [1.2, 0]];
        var projected = [];
        for (var i = 0; i < shape.length; i++) {
          var p = point(cx + dirx * shape[i][0] + lx * shape[i][1],
            cy + diry * shape[i][0] + ly * shape[i][1], z + 0.07);
          if (!p) return;
          projected.push(p);
        }
        var head = projected[projected.length - 1];
        var prev = projected[projected.length - 2];
        var hx = head.x - prev.x, hy = head.y - prev.y;
        var hl = Math.sqrt(hx * hx + hy * hy) || 1;
        hx /= hl; hy /= hl;
        var px = -hy, py = hx;
        var headLen = clamp(head.s * 1.25, 5.5, 18);
        var headW = headLen * 0.62;
        ctx.strokeStyle = MARK_ARROW;
        ctx.fillStyle = MARK_ARROW;
        ctx.lineCap = 'round';
        ctx.lineJoin = 'round';
        ctx.lineWidth = clamp(head.s * 0.24, 1.7, 7);
        ctx.beginPath();
        ctx.moveTo(projected[0].x, projected[0].y);
        for (var j = 1; j < projected.length - 1; j++) ctx.lineTo(projected[j].x, projected[j].y);
        ctx.lineTo(head.x - hx * headLen * 0.45, head.y - hy * headLen * 0.45);
        ctx.stroke();
        ctx.beginPath();
        ctx.moveTo(head.x, head.y);
        ctx.lineTo(head.x - hx * headLen + px * headW, head.y - hy * headLen + py * headW);
        ctx.lineTo(head.x - hx * headLen - px * headW, head.y - hy * headLen - py * headW);
        ctx.closePath();
        ctx.fill();
        ctx.lineCap = 'butt';
        ctx.lineJoin = 'miter';
      }
      function movementsForLane(pos, count, hasLeft, hasStraight, hasRight) {
        if (count <= 1) {
          var kinds = [];
          if (hasLeft) kinds.push('left');
          if (hasStraight || (!hasLeft && !hasRight)) kinds.push('straight');
          if (hasRight) kinds.push('right');
          if (kinds.length > 2) return ['straight'];
          return kinds.length ? kinds : ['straight'];
        }
        if (hasLeft && pos === 0) return ['left'];
        if (hasRight && pos === count - 1) return ['right'];
        if (hasStraight) return ['straight'];
        if (hasLeft && !hasRight) return ['left'];
        if (hasRight && !hasLeft) return ['right'];
        if (hasLeft && pos < count * 0.5) return ['left'];
        if (hasRight) return ['right'];
        return ['straight'];
      }
      function markingGaps(item) {
        var gaps = [];
        function add(arc, origin, degree) {
          if (arc == null || (degree || 0) < 3) return;
          gaps.push({arc: arc, radius: clamp(((origin && origin.r) || 3.5) * 0.85, 2.8, 8)});
        }
        add(item.arc1, item.s.originA, item.s.d1);
        add(item.arc2, item.s.originB, item.s.d2);
        return gaps;
      }
      function drawIntersectionArrows(item, nodeOuts) {
        var ends = [
          {node: item.s.n1, deg: item.s.d1, arc: item.arc1, atA: true},
          {node: item.s.n2, deg: item.s.d2, arc: item.arc2, atA: false}
        ];
        for (var e = 0; e < ends.length; e++) {
          var end = ends[e];
          if (end.node == null || (end.deg || 0) < 3 || end.arc == null) continue;
          var info = nodeOuts[String(end.node)];
          if (!info || !info.length) continue;
          var room = end.atA ? item.total - end.arc : end.arc;
          var back = Math.min(11, room - 1.2);
          if (back < 3.2) continue;
          var approach = sampleFrameAtArc(item.frames, item.cum, end.atA ? end.arc + back : end.arc - back);
          var arrive = sampleFrameAtArc(item.frames, item.cum, end.arc);
          if (!approach || !arrive || approach.y < 1.5 || approach.y > 120) continue;
          var inx = end.atA ? -arrive.tx : arrive.tx;
          var iny = end.atA ? -arrive.ty : arrive.ty;
          var dirx = end.atA ? -approach.tx : approach.tx;
          var diry = end.atA ? -approach.ty : approach.ty;
          var incoming = [];
          for (var li = 0; li < item.lanes.length; li++) {
            var ch = item.lanes.charAt(li);
            if (end.atA ? ch !== '-' : ch !== '+') continue;
            var off = laneOffsetAt(approach, li, item.lanes.length);
            incoming.push({
              offset: off,
              left: off * (approach.nx * (-diry) + approach.ny * dirx)
            });
          }
          if (!incoming.length) continue;
          incoming.sort(function(a, b) { return b.left - a.left; });
          var hasStraight = false, hasLeft = false, hasRight = false;
          for (var oi = 0; oi < info.length; oi++) {
            var out = info[oi];
            if (out.seg === item.s) continue;
            var ol = Math.sqrt(out.x * out.x + out.y * out.y);
            if (ol < 1e-6) continue;
            var ax = out.x / ol, ay = out.y / ol;
            var dot = inx * ax + iny * ay;
            var cross = inx * ay - iny * ax;
            if (dot > 0.8) hasStraight = true;
            else if (cross >= 0) hasLeft = true;
            else hasRight = true;
          }
          if (!hasStraight && !hasLeft && !hasRight) continue;
          var lx = -diry, ly = dirx;
          for (var pos = 0; pos < incoming.length; pos++) {
            var kinds = movementsForLane(pos, incoming.length, hasLeft, hasStraight, hasRight);
            var lane = incoming[pos];
            for (var ki = 0; ki < kinds.length; ki++) {
              var shift = (ki - (kinds.length - 1) / 2) * 1.05;
              drawPaintArrow(
                approach.x + approach.nx * lane.offset + lx * shift,
                approach.y + approach.ny * lane.offset + ly * shift,
                approach.z, dirx, diry, kinds[ki]);
            }
          }
        }
      }
      function drawLaneMarkings(prepared) {
        if (!prepared || !prepared.length) return;
        var items = [];
        for (var si = 0; si < prepared.length; si++) {
          var s = prepared[si];
          var lanes = orientedLaneString(s);
          var samples = s.samples && s.samples.length >= 2 ? s.samples : [s.a, s.b];
          if (!lanes || samples.length < 2 || (s.drive != null && s.drive <= 0.05)) continue;
          var frames = sampleFrames(samples);
          var cum = sampleCumulative(frames);
          var total = cum[cum.length - 1] || 0;
          if (total < 3) continue;
          items.push({s: s, lanes: lanes, frames: frames, cum: cum, total: total,
            arc1: closestArc(frames, cum, s.originA),
            arc2: closestArc(frames, cum, s.originB)});
        }
        var nodeOuts = {};
        function outsFor(key) {
          if (!nodeOuts[key]) nodeOuts[key] = [];
          return nodeOuts[key];
        }
        for (var i = 0; i < items.length; i++) {
          var item = items[i];
          if (item.lanes.indexOf('+') >= 0 && item.arc1 != null && item.s.n1 != null) {
            var leaveA = sampleFrameAtArc(item.frames, item.cum, item.arc1);
            if (leaveA) outsFor(String(item.s.n1)).push({seg: item.s, x: leaveA.tx, y: leaveA.ty});
          }
          if (item.lanes.indexOf('-') >= 0 && item.arc2 != null && item.s.n2 != null) {
            var leaveB = sampleFrameAtArc(item.frames, item.cum, item.arc2);
            if (leaveB) outsFor(String(item.s.n2)).push({seg: item.s, x: -leaveB.tx, y: -leaveB.ty});
          }
        }
        for (var k = 0; k < items.length; k++) {
          var drawn = items[k];
          var count = drawn.lanes.length;
          var gaps = markingGaps(drawn);
          paintCurve(drawn.frames, drawn.cum, function(fr) {
            return boundaryOffsetAt(fr, 0, count);
          }, MARK_WHITE, false, gaps);
          paintCurve(drawn.frames, drawn.cum, function(fr) {
            return boundaryOffsetAt(fr, count, count);
          }, MARK_WHITE, false, gaps);
          for (var j = 1; j < count; j++) {
            var boundary = j;
            var c1 = drawn.lanes.charAt(boundary - 1), c2 = drawn.lanes.charAt(boundary);
            if ((c1 !== '+' && c1 !== '-') || (c2 !== '+' && c2 !== '-')) continue;
            if (c1 === c2) {
              paintCurve(drawn.frames, drawn.cum, function(fr) {
                return boundaryOffsetAt(fr, boundary, count);
              }, MARK_WHITE, true, gaps);
            } else {
              paintCurve(drawn.frames, drawn.cum, function(fr) {
                return boundaryOffsetAt(fr, boundary, count) - 0.16;
              }, MARK_YELLOW, false, gaps);
              paintCurve(drawn.frames, drawn.cum, function(fr) {
                return boundaryOffsetAt(fr, boundary, count) + 0.16;
              }, MARK_YELLOW, false, gaps);
            }
          }
          drawIntersectionArrows(drawn, nodeOuts);
        }
      }
      function drawLaneGuides(path, zones) {
        // This path is the actual Lane Centering world path, already offset
        // to the selected lane. Do not combine it with route-centred lane
        // offsets/road edges: they may be in another coordinate frame.
        // The map provides lane geometry, not paint color or dash patterns,
        // so render subdued model guides and never invent yellow/white paint.
        if (!path || path.length < 2 || !Array.isArray(state.vision_lane_world)
          || state.vision_lane_world.length < 2) return;
        var width = Number(state.lane_width);
        if (!valid(width) || width < 2.4 || width > 5.5) return;
        var guide = 'rgba(114,160,205,0.38)';
        stripe(path, -width * 0.5, guide, 0.045, false, zones);
        stripe(path, width * 0.5, guide, 0.045, false, zones);
      }

      function imageReady(image) {
        return !!(image && image.complete && (image.naturalWidth || image.width) > 0
          && (image.naturalHeight || image.height) > 0);
      }
      function paintRgb(color) {
        var rgb = [color && Number(color.r), color && Number(color.g), color && Number(color.b)];
        for (var i = 0; i < rgb.length; i++) {
          if (!valid(rgb[i])) rgb[i] = 255;
        }
        if (Math.max(rgb[0], rgb[1], rgb[2]) <= 1) {
          rgb[0] *= 255; rgb[1] *= 255; rgb[2] *= 255;
        }
        for (var j = 0; j < rgb.length; j++) rgb[j] = Math.round(clamp(rgb[j], 0, 255));
        return rgb;
      }
      function getTintedEgoBody(paint) {
        var image = vehicleImages.body;
        if (!imageReady(image)) return null;
        var width = image.naturalWidth || image.width;
        var height = image.naturalHeight || image.height;
        if (!egoBodyTintCanvas) {
          egoBodyTintCanvas = document.createElement('canvas');
          egoBodyTintCanvas._adasVehicleLayer = 'tinted-body';
          egoBodyTintContext = egoBodyTintCanvas.getContext('2d');
        }
        if (!egoBodyTintContext) return null;
        if (egoBodyTintCanvas.width !== width || egoBodyTintCanvas.height !== height) {
          egoBodyTintCanvas.width = width;
          egoBodyTintCanvas.height = height;
        }
        var rgb = paintRgb(paint);
        var key = width + 'x' + height + ':' + rgb.join(',');
        if (egoBodyTintKey === key) return egoBodyTintCanvas;

        egoBodyTintContext.clearRect(0, 0, width, height);
        egoBodyTintContext.globalAlpha = 1;
        egoBodyTintContext.globalCompositeOperation = 'source-over';
        egoBodyTintContext.drawImage(image, 0, 0, width, height);
        // Color Overlay: 100% opacity, Multiply blend, clipped to the body
        // PNG's alpha so windows and transparent pixels are not paint-tinted.
        egoBodyTintContext.globalCompositeOperation = 'multiply';
        egoBodyTintContext.fillStyle = 'rgb(' + rgb.join(',') + ')';
        egoBodyTintContext.fillRect(0, 0, width, height);
        egoBodyTintContext.globalCompositeOperation = 'destination-in';
        egoBodyTintContext.drawImage(image, 0, 0, width, height);
        egoBodyTintContext.globalCompositeOperation = 'source-over';
        egoBodyTintContext.globalAlpha = 1;
        egoBodyTintKey = key;
        return egoBodyTintCanvas;
      }
      function isElectricsActive(value) {
        if (value === true) return true;
        if (typeof value === 'string') {
          var normalized = value.trim().toLowerCase();
          if (normalized === 'true' || normalized === 'on'
            || normalized === 'low' || normalized === 'high') return true;
          value = normalized;
        }
        var numeric = Number(value);
        return isFinite(numeric) && numeric > 0;
      }
      function drawEgoVehicle(length, width, paint, lightsOn) {
        var base = vehicleImages.base;
        if (!imageReady(base)) return;
        var L = clamp(Number(length) || 4.5, 2.3, 12);
        var B = clamp(Number(width) || 1.9, 1.1, 3.2);
        var anchor = point(0, -L * 0.5, 0);
        if (!anchor) return;
        var sourceWidth = base.naturalWidth || base.width;
        var sourceHeight = base.naturalHeight || base.height;
        var drawWidth = clamp(B * anchor.s * 1.1, 28, W * 0.48);
        var drawHeight = drawWidth * sourceHeight / sourceWidth;
        var drawX = anchor.x - drawWidth * 0.5;
        // Keep the complete transparent sprite inside the virtual canvas. The
        // projected rear edge is otherwise a couple of pixels below H at the
        // default ego dimensions, which becomes visible after responsive fit.
        var drawY = Math.min(anchor.y - drawHeight, H - drawHeight - 6);

        ctx.save();
        ctx.globalAlpha = 1;
        ctx.globalCompositeOperation = 'source-over';
        // The headlight beam sits under the car silhouette; it should illuminate
        // the road without painting over the white vehicle base.
        if (lightsOn && imageReady(vehicleImages.frontLights)) {
          ctx.drawImage(vehicleImages.frontLights, drawX, drawY, drawWidth, drawHeight);
        }
        // Supplied transparent sedan replaces the old geometric ego drawing.
        ctx.drawImage(base, drawX, drawY, drawWidth, drawHeight);
        if (lightsOn && imageReady(vehicleImages.rearLights)) {
          ctx.drawImage(vehicleImages.rearLights, drawX, drawY, drawWidth, drawHeight);
        }
        var tintedBody = getTintedEgoBody(paint);
        if (tintedBody) ctx.drawImage(tintedBody, drawX, drawY, drawWidth, drawHeight);
        ctx.restore();
      }
      function drawTrafficModels(carList) {
        ensureTrafficRenderer();
        if (!trafficRenderer || typeof trafficRenderer.render !== 'function') return;
        var vehicles = [];
        for (var i = 0; i < carList.length; i++) {
          var v = carList[i];
          vehicles.push({id: v.id, x: v.x, y: v.y, z: v.groundZ, angle: v.angle,
            len: v.car.len, wid: v.car.wid, hei: v.car.hei,
            speed: v.car.speed, lights: v.car.lights, brake: v.car.brake,
            reverse: v.car.reverse, kind: v.car.kind || 'car'});
        }
        try {
          if (trafficRenderer.render(vehicles, view.dpr) && trafficRenderer.canvas) {
            ctx.save();
            ctx.globalAlpha = 1;
            ctx.globalCompositeOperation = 'source-over';
            ctx.drawImage(trafficRenderer.canvas, 0, 0, W, H);
            ctx.restore();
          }
        } catch (e) {
          if (window.console && window.console.error) {
            window.console.error('Autopilot Vision 3D traffic frame failed', e);
          }
        }
      }
      function trafficLightState(light) {
        var name = String(light && light.state || '').toLowerCase();
        if (name.indexOf('red') >= 0) return 'red';
        if (name.indexOf('yellow') >= 0 || name.indexOf('amber') >= 0) return 'yellow';
        if (name.indexOf('green') >= 0) return 'green';
        if (light && valid(light.r) && valid(light.g) && valid(light.b)) {
          if (light.r > 0.8 && light.g < 0.25) return 'red';
          if (light.r > 0.5 && light.g > 0.35) return 'yellow';
          if (light.g > 0.5) return 'green';
        }
        return 'unknown';
      }
      function drawTrafficLightFixture(rel, groundZ, stateName, distance) {
        if (!rel || !valid(rel.x) || !valid(rel.y)
          || rel.y < -8 || rel.y > 150 || Math.abs(rel.x) > 45) return;
        groundZ = valid(groundZ) ? groundZ : 0;
        var foot = point(rel.x, rel.y, groundZ);
        var lower = point(rel.x, rel.y, groundZ + 2.45);
        var upper = point(rel.x, rel.y, groundZ + 4.05);
        if (!foot || !lower || !upper) return;

        var lampR = clamp(upper.s * 0.12, 1.5, 4.8);
        var boxW = lampR * 2.8, boxH = lampR * 6.2;
        var boxX = upper.x - boxW * 0.5;
        var boxY = (lower.y + upper.y) * 0.5 - boxH * 0.5;
        ctx.strokeStyle = 'rgba(76,79,84,0.82)';
        ctx.lineWidth = Math.max(0.8, lampR * 0.32);
        ctx.beginPath(); ctx.moveTo(foot.x, foot.y); ctx.lineTo(foot.x, boxY + boxH); ctx.stroke();
        ctx.fillStyle = '#10151b';
        ctx.fillRect(boxX, boxY, boxW, boxH);
        ctx.strokeStyle = 'rgba(150,165,180,0.82)';
        ctx.lineWidth = Math.max(0.7, lampR * 0.22);
        ctx.strokeRect(boxX, boxY, boxW, boxH);

        var name = String(stateName || 'unknown').toLowerCase();
        var flashing = name.indexOf('flashing') >= 0;
        var flashOn = !flashing || (Date.now() % 1000 < 550);
        var lamps = [
          { key: 'red', y: 1.25, color: '255,55,48' },
          { key: 'yellow', y: 3.1, color: '255,195,45' },
          { key: 'green', y: 4.95, color: '55,225,105' }
        ];
        for (var i = 0; i < lamps.length; i++) {
          var active = name.indexOf(lamps[i].key) >= 0 && flashOn;
          var cx = upper.x, cy = boxY + lamps[i].y * lampR;
          ctx.beginPath(); ctx.arc(cx, cy, lampR * 0.64, 0, Math.PI * 2);
          if (active) {
            ctx.fillStyle = 'rgba(' + lamps[i].color + ',0.98)';
            ctx.shadowColor = 'rgba(' + lamps[i].color + ',0.9)';
            ctx.shadowBlur = lampR * 1.7;
          } else {
            ctx.fillStyle = 'rgba(' + lamps[i].color + ',0.16)';
            ctx.shadowBlur = 0;
          }
          ctx.fill(); ctx.shadowBlur = 0;
        }

        var label = name.indexOf('red') >= 0 && name.indexOf('yellow') >= 0 ? 'RED + YELLOW'
          : name.indexOf('red') >= 0 ? 'RED'
          : (name.indexOf('yellow') >= 0 || name.indexOf('amber') >= 0) ? 'YELLOW'
          : name.indexOf('green') >= 0 ? 'GREEN' : 'UNKNOWN';
        ctx.fillStyle = label === 'RED' || label === 'RED + YELLOW' ? 'rgba(255,105,95,0.98)'
          : label === 'GREEN' ? 'rgba(110,245,145,0.98)'
          : label === 'YELLOW' ? 'rgba(255,215,100,0.98)' : 'rgba(220,225,232,0.9)';
        ctx.font = 'bold ' + Math.max(7, lampR * 1.25) + 'px Arial, sans-serif';
        ctx.textAlign = 'center'; ctx.textBaseline = 'top';
        ctx.fillText(label, upper.x, boxY + boxH + 2);
        if (valid(distance) && distance >= 0) {
          ctx.font = 'bold ' + Math.max(7, lampR * 1.05) + 'px Arial, sans-serif';
          ctx.fillText(Math.round(distance) + ' m', upper.x, boxY + boxH + lampR * 2.0);
        }
        ctx.textAlign = 'left'; ctx.textBaseline = 'alphabetic';
      }
      function drawRoadSign(rel, groundZ, kind, stateName, distance) {
        if (!rel || !valid(rel.x) || !valid(rel.y)
          || rel.y < -8 || rel.y > 150 || Math.abs(rel.x) > 45) return;
        var name = String(stateName || '').toLowerCase();
        var signKind = String(kind || '').toLowerCase();
        var isStop = signKind === 'briefstop' || name.indexOf('basicstop') >= 0
          || name.indexOf('stop') >= 0;
        var isYield = signKind === 'yield' || name.indexOf('yield') >= 0;
        var isSlow = signKind === 'slow' || name.indexOf('slow') >= 0;
        var center = point(rel.x, rel.y, (valid(groundZ) ? groundZ : 0) + 2.35);
        var poleBase = point(rel.x, rel.y, valid(groundZ) ? groundZ : 0);
        if (!center || !poleBase) return;
        var radius = clamp(center.s * 0.16, 5, 11);
        var label = isStop ? 'STOP' : isYield ? 'YIELD' : isSlow ? 'SLOW' : 'SIGN';
        ctx.strokeStyle = 'rgba(86,91,98,0.8)'; ctx.lineWidth = Math.max(0.8, radius * 0.12);
        ctx.beginPath(); ctx.moveTo(poleBase.x, poleBase.y); ctx.lineTo(center.x, center.y + radius); ctx.stroke();
        ctx.beginPath();
        if (isStop) {
          for (var i = 0; i < 8; i++) {
            var a = (i / 8) * Math.PI * 2 + Math.PI / 8;
            var x = center.x + Math.cos(a) * radius, y = center.y + Math.sin(a) * radius;
            if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
          }
          ctx.closePath(); ctx.fillStyle = '#c9232b'; ctx.fill();
          ctx.strokeStyle = '#ffffff'; ctx.lineWidth = Math.max(1, radius * 0.12); ctx.stroke();
        } else if (isYield) {
          ctx.moveTo(center.x, center.y + radius);
          ctx.lineTo(center.x - radius * 0.88, center.y - radius * 0.62);
          ctx.lineTo(center.x + radius * 0.88, center.y - radius * 0.62);
          ctx.closePath(); ctx.fillStyle = '#f4f4f0'; ctx.fill();
          ctx.strokeStyle = '#c9232b'; ctx.lineWidth = Math.max(1.2, radius * 0.2); ctx.stroke();
        } else {
          ctx.moveTo(center.x, center.y - radius);
          ctx.lineTo(center.x + radius, center.y);
          ctx.lineTo(center.x, center.y + radius);
          ctx.lineTo(center.x - radius, center.y);
          ctx.closePath(); ctx.fillStyle = '#e4bd42'; ctx.fill();
          ctx.strokeStyle = '#f7f1da'; ctx.lineWidth = Math.max(0.8, radius * 0.1); ctx.stroke();
        }
        ctx.fillStyle = isStop ? '#ffffff' : '#24272b';
        ctx.font = 'bold ' + Math.max(6, radius * (isYield ? 0.46 : 0.52)) + 'px Arial, sans-serif';
        ctx.textAlign = 'center'; ctx.textBaseline = 'middle';
        ctx.fillText(label, center.x, center.y);
        if (valid(distance) && distance >= 0) {
          ctx.fillStyle = 'rgba(245,247,250,0.94)';
          ctx.font = 'bold ' + Math.max(7, radius * 0.72) + 'px Arial, sans-serif';
          ctx.textBaseline = 'top'; ctx.fillText(Math.round(distance) + ' m', center.x, center.y + radius + 2);
        }
        ctx.textAlign = 'left'; ctx.textBaseline = 'alphabetic';
      }
      function drawTraffic(pose, autopilotSignalWorld, reference) {
        var lights = state.vision_traffic_lights_world || [];
        for (var i = 0; i < lights.length; i++) {
          var light = lights[i];
          if (!valid(light.x) || !valid(light.y)) continue;
          if (autopilotSignalWorld) {
            var dx = light.x - autopilotSignalWorld.x, dy = light.y - autopilotSignalWorld.y;
            if (dx * dx + dy * dy < 9) continue;
          }
          var rel = local(light, pose);
          if (rel.y < 4 || rel.y > 135 || Math.abs(rel.x) > 42) continue;
          var groundZ = valid(light.z) ? light.z - (pose.gz || 0) : 0;
          var hasDirection = valid(light.dirx) && valid(light.diry);
          var dirx = hasDirection ? light.dirx * pose.rx + light.diry * pose.ry : null;
          var diry = hasDirection ? light.dirx * pose.fx + light.diry * pose.fy : null;
          if (!roadLevelMatches(groundZ, rel.x, rel.y, reference)
            || !fixtureDirectionMatches(dirx, diry, rel.x, rel.y, pose, reference)) continue;
          drawTrafficLightFixture(rel, groundZ, trafficLightState(light), null);
        }
      }
      function drawAutopilotSignal(pose, reference) {
        var rel = null, groundZ = 0;
        var worldSignal = state.autopilot_signal_world;
        if (worldSignal && valid(worldSignal.x) && valid(worldSignal.y)) {
          rel = local(worldSignal, pose);
          groundZ = valid(worldSignal.z) ? worldSignal.z - (pose.gz || 0) : 0;
        } else if (state.autopilot_signal_rel && valid(state.autopilot_signal_rel.x)
          && valid(state.autopilot_signal_rel.y)) {
          rel = state.autopilot_signal_rel;
          groundZ = valid(rel.z) ? rel.z : 0;
        }
        if (!rel) return;
        if (!roadLevelMatches(groundZ, rel.x, rel.y, reference)) return;
        var kind = state.autopilot_signal_kind;
        var stateName = state.autopilot_signal_state;
        var name = String(stateName || '').toLowerCase();
        var k = String(kind || '').toLowerCase();
        var isTrafficLight = name.indexOf('trafficlight') >= 0 || k === 'go' || k === 'alert' || k === 'stop';
        if (isTrafficLight) {
          var lightState = stateName;
          if (name.indexOf('red') < 0 && name.indexOf('yellow') < 0 && name.indexOf('green') < 0) {
            lightState = k === 'go' ? 'green' : k === 'alert' ? 'yellow' : k === 'stop' ? 'red' : 'unknown';
          }
          drawTrafficLightFixture(rel, groundZ, lightState, state.autopilot_signal_stopdist);
        } else {
          drawRoadSign(rel, groundZ, kind, stateName, state.autopilot_signal_stopdist);
        }
      }
      function drawSpeedLimitSign() {
        var limit = Number(state.speed_limit);
        if (!valid(limit) || limit <= 0) return;
        var x = 48, y = 48, r = 25;
        ctx.beginPath(); ctx.arc(x, y, r, 0, Math.PI * 2);
        ctx.fillStyle = '#f4f5f3'; ctx.fill();
        ctx.strokeStyle = '#d8232a'; ctx.lineWidth = 3.5; ctx.stroke();
        ctx.fillStyle = '#17191c'; ctx.font = 'bold 17px Arial, sans-serif';
        ctx.textAlign = 'center'; ctx.textBaseline = 'middle';
        ctx.fillText(String(Math.round(limit)), x, y + 1);
        ctx.fillStyle = 'rgba(230,235,240,0.9)';
        ctx.font = 'bold 8px Arial, sans-serif'; ctx.textBaseline = 'top';
        ctx.fillText('LIMIT', x, y + r + 3);
        if (state.speed_limit_source) {
          ctx.font = '7px Arial, sans-serif';
          ctx.fillText(String(state.speed_limit_source).toUpperCase(), x, y + r + 12);
        }
        ctx.textAlign = 'left'; ctx.textBaseline = 'alphabetic';
      }
      function drawAutopilotSignalStatus() {
        var rawState = String(state.autopilot_signal_state || '').toLowerCase();
        var kind = String(state.autopilot_signal_kind || '').toLowerCase();
        if (!rawState && !kind) return;
        var label = rawState.indexOf('red') >= 0 && rawState.indexOf('yellow') >= 0 ? 'RED + YELLOW'
          : rawState.indexOf('red') >= 0 ? 'RED'
          : (rawState.indexOf('yellow') >= 0 || kind === 'alert') ? 'YELLOW'
          : (rawState.indexOf('green') >= 0 || kind === 'go') ? 'GREEN'
          : kind === 'briefstop' ? 'STOP'
          : kind === 'yield' ? 'YIELD'
          : kind === 'slow' ? 'SLOW'
          : kind === 'stop' ? 'RED' : 'SIGNAL';
        var distance = Number(state.autopilot_signal_stopdist);
        var text = label + (valid(distance) && distance >= 0 ? ' · ' + Math.round(distance) + ' m' : '');
        var width = clamp(text.length * 7.2 + 18, 72, 220);
        var x = W - width - 12, y = 12, height = 25;
        ctx.fillStyle = 'rgba(17,22,29,0.88)';
        ctx.fillRect(x, y, width, height);
        ctx.strokeStyle = 'rgba(185,198,214,0.6)'; ctx.lineWidth = 1;
        ctx.strokeRect(x, y, width, height);
        ctx.fillStyle = label === 'RED' || label === 'RED + YELLOW' || label === 'STOP'
          ? 'rgba(255,115,105,0.98)' : label === 'GREEN' ? 'rgba(110,245,145,0.98)'
          : label === 'YELLOW' || label === 'YIELD' || label === 'SLOW'
            ? 'rgba(255,215,100,0.98)' : 'rgba(225,232,240,0.95)';
        ctx.font = 'bold 11px Arial, sans-serif';
        ctx.textAlign = 'center'; ctx.textBaseline = 'middle';
        ctx.fillText(text, x + width * 0.5, y + height * 0.5);
        ctx.textAlign = 'left'; ctx.textBaseline = 'alphabetic';
      }
      function drawPedestrians(pose) {
        var peds = state.peds || [];
        for (var i = 0; i < peds.length; i++) {
          var p = peds[i];
          var origin = world(p, newPose || pose);
          var loc = local(origin, pose);
          if (loc.y < 1 || loc.y > 80 || Math.abs(loc.x) > 28) continue;
          var feetZ = valid(p.z) ? p.z - (pose.gz || 0) : 0;
          var feet = point(loc.x, loc.y, feetZ), torso = point(loc.x, loc.y, feetZ + 1.12);
          var head = point(loc.x, loc.y, feetZ + 1.73);
          if (!feet || !head || !torso) continue;
          ctx.fillStyle = 'rgba(173,177,178,0.86)';
          ctx.strokeStyle = ctx.fillStyle; ctx.lineWidth = clamp(head.s * 0.055, 1, 3.8);
          ctx.beginPath(); ctx.arc(head.x, head.y, clamp(head.s * 0.105, 1.3, 5), 0, Math.PI * 2); ctx.fill();
          ctx.beginPath(); ctx.moveTo(torso.x, torso.y); ctx.lineTo(feet.x, feet.y);
          ctx.moveTo(torso.x, torso.y); ctx.lineTo(torso.x - head.s * 0.22, torso.y + head.s * 0.32);
          ctx.moveTo(torso.x, torso.y); ctx.lineTo(torso.x + head.s * 0.22, torso.y + head.s * 0.32); ctx.stroke();
        }
      }
      function drawLidar(pose) {
        var cloud = state.vision_lidar_world || [];
        for (var i = 0; i < cloud.length; i++) {
          var q = local(cloud[i], pose);
          if (q.y < -5 || q.y > 90 || Math.abs(q.x) > 44) continue;
          var p = point(q.x, q.y, clamp(cloud[i].z, 0, 3) * 0.55);
          if (!p || p.x < 0 || p.x > W || p.y < 0 || p.y > H) continue;
          // Neutral curb/wall evidence, not orange blobs obscuring the road.
          ctx.globalAlpha = clamp((cloud[i].z || 0) * 0.17, 0.07, 0.32);
          ctx.fillStyle = cloud[i].z < 0.35 ? '#778085' : '#aaa9a3';
          var size = clamp(p.s * 0.045, 0.6, 2.4);
          ctx.fillRect(p.x, p.y, size, size);
        }
        ctx.globalAlpha = 1;
      }
      function drawFrame(now) {
        if (view.width < 32 || view.height < 32) return;
        var pose = displayPose(now);
        // Always contain the 16:9 scene so roads and vehicle silhouettes share
        // the same projection without responsive cropping.
        var scale = Math.min(view.width / W, view.height / H);
        ctx.setTransform(view.dpr, 0, 0, view.dpr, 0, 0);
        ctx.fillStyle = '#131416';
        ctx.fillRect(0, 0, view.width, view.height);
        ctx.save();
        ctx.translate(view.width * 0.5, view.height * 0.5);
        ctx.scale(scale, scale);
        ctx.translate(-W * 0.5, -H * 0.5);

        // The ground is visible all the way to the top. Dark atmospheric
        // distance replaces the old huge black sky/horizon band.
        ctx.fillStyle = gradient([[0, '#0d0e0f'], [0.2, '#111213'],
          [0.5, '#151618'], [1, '#171819']]);
        ctx.fillRect(0, 0, W, H);

        var laneModel = pathLocal(state.vision_lane_world, pose);
        var lane = laneModel;
        var route = smoothPathPoints(pathLocal(state.vision_route_world, pose), 2);
        var reference = route.length > 1 ? route : laneModel;
        var prepared = prepareRoads(roadData.roads, pose, reference);
        drawNetwork(prepared);
        if (!prepared.length && !(roadData.total || state.autopilot_roads_total)) {
          // No fabricated map. A quiet neutral surface until graph loads.
          ctx.fillStyle = gradient([[0, '#0d0e0f'], [1, '#1a1b1d']]);
          ctx.fillRect(0, H * 0.40, W, H * 0.60);
        }
        var farHaze = ctx.createLinearGradient(0, 20, 0, 125);
        farHaze.addColorStop(0, 'rgba(12,13,14,0.56)');
        farHaze.addColorStop(0.50, 'rgba(12,13,14,0.18)');
        farHaze.addColorStop(1, 'rgba(12,13,14,0)');
        ctx.fillStyle = farHaze; ctx.fillRect(0, 0, W, 125);
        drawLaneMarkings(prepared);

        if (lane.length < 2) lane = route;
        if (lane.length < 2) lane = nearestRoadPath(prepared);
        var zones = intersectionZones(prepared, lane);
        if (state.autopilot_active && route.length > 1) {
          routeBand(route, state.lane_width || 3.5);
        }
        drawLaneGuides(laneModel.length >= 2 ? laneModel : null, zones);
        drawLidar(pose);
        drawTraffic(pose, state.autopilot_signal_world, reference);
        drawAutopilotSignal(pose, reference);
        drawPedestrians(pose);

        var carList = [];
        for (var id in newCars) {
          if (!Object.prototype.hasOwnProperty.call(newCars, id)) continue;
          var car = newCars[id], old = oldCars[id], t = pose.alpha;
          var wx = old ? old.x + (car.x - old.x) * t : car.x;
          var wy = old ? old.y + (car.y - old.y) * t : car.y;
          var wz = old && valid(old.z) && valid(car.z)
            ? old.z + (car.z - old.z) * t : car.z;
          var lc = local({x: wx, y: wy}, pose);
          if (lc.y < -10 || lc.y > 125 || Math.abs(lc.x) > 45) continue;
          var vehicleGroundZ = valid(wz)
            ? wz - (Number(car.hei) || 1.5) * 0.5 - (pose.gz || 0) : 0;
          if (!roadLevelMatches(vehicleGroundZ, lc.x, lc.y, reference)) continue;
          var hfx = car.fx, hfy = car.fy;
          var angle = Math.atan2(hfx * pose.rx + hfy * pose.ry,
            hfx * pose.fx + hfy * pose.fy);
          carList.push({id: id, x: lc.x, y: lc.y, z: wz, groundZ: vehicleGroundZ,
            angle: angle, car: car});
        }
        carList.sort(function(a, b) { return b.y - a.y; });
        drawTrafficModels(carList);
        // This explicit flag comes from the canonical lights_state mode;
        // stale low/high-beam or brake-light values must not latch the layer.
        var egoRearLightsOn = isElectricsActive(state.ego_lights_on);
        drawEgoVehicle(state.ego_len, state.ego_wid, state.ego_color, egoRearLightsOn);
        drawSpeedLimitSign();
        drawAutopilotSignalStatus();
        ctx.restore();
      }

      function syncSize() {
        var width = canvas.clientWidth, height = canvas.clientHeight;
        if (width < 32 || height < 32) return;
        var dpr = clamp(window.devicePixelRatio || 1, 1, 2);
        var pxWidth = Math.round(width * dpr), pxHeight = Math.round(height * dpr);
        if (canvas.width !== pxWidth || canvas.height !== pxHeight) {
          canvas.width = pxWidth; canvas.height = pxHeight;
        }
        view.width = width; view.height = height; view.dpr = dpr;
      }
      function syncVehicleRenderRect() {
        if (disposed || !canvas || !canvas.getBoundingClientRect) return;
        var bounds = canvas.getBoundingClientRect();
        var x = bounds.left, y = bounds.top, width = bounds.width, height = bounds.height;
        if (width < 32 || height < 32) {
          x = y = width = height = 0;
        } else {
          var aspect = W / H;
          if (width / height > aspect) {
            var fittedWidth = height * aspect;
            x += (width - fittedWidth) * 0.5;
            width = fittedWidth;
          } else {
            var fittedHeight = width / aspect;
            y += (height - fittedHeight) * 0.5;
            height = fittedHeight;
          }
          var dpr = clamp(window.devicePixelRatio || 1, 1, 2);
          x = Math.round(x * dpr); y = Math.round(y * dpr);
          width = Math.round(width * dpr); height = Math.round(height * dpr);
        }
        var signature = [x, y, width, height].join(',');
        var now = Date.now();
        if (signature === lastVehicleRect && now - lastVehicleRectSentAt < 500) return;
        lastVehicleRect = signature;
        lastVehicleRectSentAt = now;
        try {
          bngApi.engineLua('extensions.driver_assistance_angelo234.setAutopilotVisionViewRect(' +
            x + ',' + y + ',' + width + ',' + height + ')');
        } catch (e) { /* the extension may still be loading */ }
      }
      function syncSizeAndVehicleView() {
        syncSize();
        syncVehicleRenderRect();
      }
      function renderLoop(now) {
        if (disposed) return;
        if (now - lastDraw > 32) {
          syncSize();
          drawFrame(now);
          lastDraw = now;
        }
        raf = window.requestAnimationFrame(renderLoop);
      }

      function receive(raw) {
        var data;
        try { data = typeof raw === 'string' ? JSON.parse(raw) : raw; }
        catch (e) { return false; }
        if (!data || typeof data !== 'object' || Array.isArray(data)
          || (!data.vision_pose && !data.ego_color && !valid(data.speed))) return false;
        var pose = normalizedPose(data.vision_pose);
        if (pose) {
          var now = (window.performance && performance.now) ? performance.now() : Date.now();
          var jumped = newPose && (Math.abs(pose.x - newPose.x) > 25 ||
            Math.abs(pose.y - newPose.y) > 25 ||
            pose.fx * newPose.fx + pose.fy * newPose.fy < 0.25);
          if (jumped) { oldPose = null; oldCars = {}; }
          else { oldPose = newPose; oldCars = newCars; }
          if (poseReceivedAt && !jumped) poseInterval = clamp(now - poseReceivedAt, 75, 220);
          poseReceivedAt = now;
          newPose = pose;
          newCars = {};
          var cars = data.nearby_vehicles || [];
          for (var i = 0; i < cars.length; i++) {
            var v = cars[i];
            if (!valid(v.x) || !valid(v.y)) continue;
            var wp = world(v, pose);
            newCars[String(v.id != null ? v.id : i)] = {
              x: wp.x, y: wp.y, z: valid(v.z) ? v.z : null,
              fx: pose.fx * (valid(v.heading) ? v.heading : 1) +
                pose.rx * (valid(v.hl) ? v.hl : 0),
              fy: pose.fy * (valid(v.heading) ? v.heading : 1) +
                pose.ry * (valid(v.hl) ? v.hl : 0),
              len: v.len, wid: v.wid, hei: v.hei, speed: v.speed,
              lights: !!v.lights, brake: !!v.brake, reverse: !!v.reverse,
              kind: typeof v.kind === 'string' && v.kind ? v.kind : 'car'
            };
          }
        }
        state = data;
        canvas.title = 'ADAS+ Autopilot Vision: ' + (roadData.count || 0) +
          ' nearby roads / ' + (roadData.total || data.autopilot_roads_total || 0) + ' map links' +
          (valid(data.speed) ? ' / ' + Math.round(data.speed) + ' km/h' : '') +
          (roadData.error || data.autopilot_roads_error
            ? ' (' + (roadData.error || data.autopilot_roads_error) + ')' : '');
        return true;
      }
      function safeReceive(data) {
        // messageFromEngine may pass either the raw status or a {source,data}
        // envelope. Accept either shape; source names vary across UI bridges.
        for (var depth = 0; depth < 3 && data && typeof data === 'object'
          && Object.prototype.hasOwnProperty.call(data, 'data'); depth++) {
          data = data.data;
        }
        if (typeof data === 'string' && data.indexOf('error') === 0) return false;
        return receive(data);
      }
      function receiveRoadData(raw) {
        var data;
        try { data = typeof raw === 'string' ? JSON.parse(raw) : raw; }
        catch (e) { return; }
        if (!data || typeof data !== 'object' || !Array.isArray(data.roads)) return;
        roadData = {roads: data.roads, count: data.count || data.roads.length,
          total: data.total || 0, error: data.error || null};
      }
      var unbind = $scope.$on('messageFromEngine', function (event, payload) {
        if (!payload) return;
        if (safeReceive(payload)) lastMessageAt = Date.now();
      });

      function poll() {
        if (disposed || statusPollInFlight) return;
        statusPollInFlight = true;
        var requestId = ++statusPollSeq;
        statusPollTimeout = setTimeout(function () {
          if (requestId !== statusPollSeq) return;
          statusPollInFlight = false;
          statusPollTimeout = null;
        }, 1500);
        try {
          bngApi.engineLua('extensions.driver_assistance_angelo234.getADASStatus()', function (data) {
            if (requestId !== statusPollSeq) return;
            statusPollInFlight = false;
            if (statusPollTimeout) clearTimeout(statusPollTimeout);
            statusPollTimeout = null;
            if (!disposed) safeReceive(data);
          });
        } catch (e) {
          if (requestId === statusPollSeq) {
            statusPollInFlight = false;
            if (statusPollTimeout) clearTimeout(statusPollTimeout);
            statusPollTimeout = null;
          }
        }
      }
      function pollRoads() {
        if (disposed) return;
        bngApi.engineLua('extensions.driver_assistance_angelo234.getADASVisionRoadData()', function (data) {
          if (disposed) return;
          receiveRoadData(data);
          // This is the comparatively large static-map payload. Five requests
          // per second are enough; ego motion is interpolated every frame.
          roadTimer = setTimeout(pollRoads, 450);
        });
      }
      function probe() {
        if (disposed) return;
        bngApi.engineLua('(extensions.driver_assistance_angelo234 or {}).getADASStatus ~= nil', function (present) {
          if (disposed) return;
          // Keep engine messages as the fast path, but poll at a bounded rate
          // whenever that stream goes quiet. This prevents a frozen canvas if
          // the UI message bridge drops/bypasses messageFromEngine broadcasts.
          if (present === true) {
            poll();
            pollRoads();
            statusTimer = setInterval(function () {
              if (!lastMessageAt || Date.now() - lastMessageAt > 300) poll();
            }, 180);
          }
          else probeTimer = setTimeout(probe, 1000);
        });
      }
      if (window.ResizeObserver) {
        resizeObserver = new window.ResizeObserver(syncSizeAndVehicleView);
        resizeObserver.observe(canvas);
      }
      window.addEventListener('resize', syncSizeAndVehicleView);
      syncSizeAndVehicleView();
      ensureTrafficRenderer();
      vehicleRectTimer = setInterval(syncVehicleRenderRect, 250);
      raf = window.requestAnimationFrame(renderLoop);
      probeTimer = setTimeout(probe, 200);
      $scope.$on('$destroy', function () {
        disposed = true;
        if (roadTimer) clearTimeout(roadTimer);
        if (probeTimer) clearTimeout(probeTimer);
        if (statusTimer) clearInterval(statusTimer);
        if (statusPollTimeout) clearTimeout(statusPollTimeout);
        if (vehicleRectTimer) clearInterval(vehicleRectTimer);
        statusPollSeq++;
        statusPollInFlight = false;
        if (raf) window.cancelAnimationFrame(raf);
        if (resizeObserver) resizeObserver.disconnect();
        if (typeof unbind === 'function') unbind();
        window.removeEventListener('resize', syncSizeAndVehicleView);
        if (trafficRenderer && typeof trafficRenderer.dispose === 'function') {
          try { trafficRenderer.dispose(); } catch (e) { /* renderer may already be disposed */ }
        }
        try {
          bngApi.engineLua('extensions.driver_assistance_angelo234.setAutopilotVisionViewRect(0,0,0,0)');
        } catch (e) { /* game instance may already be stopping */ }
      });
    }]
  };
}]);
