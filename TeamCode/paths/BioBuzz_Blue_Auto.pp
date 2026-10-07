{
  "version": "1.5.0",
  "startPoint": {
    "x": 135,
    "y": 72,
    "headingDeg": 180,
    "name": "Blue start · wall + middle seam",
    "locked": true
  },
  "lines": [
    {
      "id": "blue-start-to-pollen",
      "kind": "atomic",
      "name": "Blue: start to flower pickup approach",
      "endPoint": { "x": 120, "y": 96, "name": "Blue flower pickup approach" },
      "controlPoints": [],
      "heading": { "type": "constant", "degrees": 180 },
      "color": "#3b82f6",
      "locked": false,
      "waitAfterMs": 1000,
      "waitAfterName": "Intake ON at pickup only"
    },
    {
      "id": "blue-pollen-to-hive-aim",
      "kind": "atomic",
      "name": "Blue: pickup to rear-cell aiming standoff",
      "endPoint": { "x": 84.75, "y": 126, "name": "Blue HIVE aim standoff · 54 in from pivot" },
      "controlPoints": [],
      "heading": { "type": "linear", "startDeg": 180, "endDeg": 270 },
      "color": "#06b6d4",
      "locked": false
    }
  ],
  "shapes": [],
  "sequence": [
    { "kind": "path", "lineId": "blue-start-to-pollen" },
    { "kind": "path", "lineId": "blue-pollen-to-hive-aim" }
  ],
  "activePaths": ["blue-start-to-pollen", "blue-pollen-to-hive-aim"],
  "fieldPoints": [],
  "settings": {
    "xVelocity": 40,
    "yVelocity": 40,
    "aVelocity": 3.141592653589793,
    "kFriction": 0.1,
    "rWidth": 18,
    "rHeight": 18,
    "safetyMargin": 1,
    "maxVelocity": 30,
    "maxAcceleration": 24,
    "maxDeceleration": 24,
    "fieldMap": "biobuzz.webp",
    "showGhostPaths": false,
    "showOnionLayers": true,
    "onionLayerSpacing": 6,
    "onionColor": "#3b82f6",
    "showHeadingArrow": true,
    "showCurrentTValue": false,
    "pathOpacity": 1
  }
}
