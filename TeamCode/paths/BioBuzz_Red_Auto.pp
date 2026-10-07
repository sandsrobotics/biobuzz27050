{
  "version": "1.5.0",
  "startPoint": {
    "x": 9,
    "y": 72,
    "headingDeg": 0,
    "name": "Red start · wall + middle seam",
    "locked": true
  },
  "lines": [
    {
      "id": "red-start-to-pollen",
      "kind": "atomic",
      "name": "Red: start to flower pickup approach",
      "endPoint": { "x": 24, "y": 48, "name": "Red flower pickup approach" },
      "controlPoints": [],
      "heading": { "type": "constant", "degrees": 0 },
      "color": "#ef4444",
      "locked": false,
      "waitAfterMs": 1000,
      "waitAfterName": "Intake ON at pickup only"
    },
    {
      "id": "red-pollen-to-hive-aim",
      "kind": "atomic",
      "name": "Red: pickup to audience-cell aiming standoff",
      "endPoint": { "x": 59.25, "y": 18, "name": "Red HIVE aim standoff · 54 in from pivot" },
      "controlPoints": [],
      "heading": { "type": "linear", "startDeg": 0, "endDeg": 90 },
      "color": "#f97316",
      "locked": false
    }
  ],
  "shapes": [],
  "sequence": [
    { "kind": "path", "lineId": "red-start-to-pollen" },
    { "kind": "path", "lineId": "red-pollen-to-hive-aim" }
  ],
  "activePaths": ["red-start-to-pollen", "red-pollen-to-hive-aim"],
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
    "onionColor": "#ef4444",
    "showHeadingArrow": true,
    "showCurrentTValue": false,
    "pathOpacity": 1
  }
}
