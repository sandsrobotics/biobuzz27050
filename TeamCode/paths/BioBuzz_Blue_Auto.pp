{
  "version": "1.5.0",
  "startPoint": {
    "x": 84.75,
    "y": 130,
    "headingDeg": 270,
    "name": "Blue auto start \u00b7 Rear Hive side",
    "locked": true
  },
  "lines": [
    {
      "id": "blue-garden-entry",
      "kind": "atomic",
      "name": "Garden entry",
      "endPoint": {
        "x": 84.75,
        "y": 124,
        "name": "Garden entry"
      },
      "controlPoints": [],
      "heading": {
        "type": "linear",
        "startDeg": 270,
        "endDeg": 0
      },
      "color": "#3b82f6",
      "locked": false
    },
    {
      "id": "blue-garden-curve",
      "kind": "atomic",
      "name": "Garden sweep curve",
      "endPoint": {
        "x": 93.75,
        "y": 134,
        "name": "Garden sweep curve end"
      },
      "controlPoints": [
        {
          "x": 84.75,
          "y": 134
        }
      ],
      "heading": {
        "type": "constant",
        "degrees": 0
      },
      "color": "#06b6d4",
      "locked": false
    },
    {
      "id": "blue-garden-line",
      "kind": "atomic",
      "name": "Garden sweep line",
      "endPoint": {
        "x": 132.5,
        "y": 134,
        "name": "Garden sweep end"
      },
      "controlPoints": [],
      "heading": {
        "type": "constant",
        "degrees": 0
      },
      "color": "#06b6d4",
      "locked": false,
      "waitAfterMs": 2000,
      "waitAfterName": "Garden dwell \u00b7 intake ON"
    },
    {
      "id": "blue-far-hive-approach",
      "kind": "atomic",
      "name": "Far Hive approach",
      "endPoint": {
        "x": 124,
        "y": 130,
        "name": "Hive approach"
      },
      "controlPoints": [],
      "heading": {
        "type": "constant",
        "degrees": 0
      },
      "color": "#06b6d4",
      "locked": false
    },
    {
      "id": "blue-far-hive-curve",
      "kind": "atomic",
      "name": "Far Hive curve",
      "endPoint": {
        "x": 84.75,
        "y": 18,
        "name": "Far Hive standoff"
      },
      "controlPoints": [
        {
          "x": 124,
          "y": 18
        }
      ],
      "heading": {
        "type": "linear",
        "startDeg": 0,
        "endDeg": 90
      },
      "color": "#06b6d4",
      "locked": false,
      "waitAfterMs": 1500,
      "waitAfterName": "Far Hive shot \u00b7 1.5 s"
    },
    {
      "id": "blue-loading-zone",
      "kind": "atomic",
      "name": "Loading Zone",
      "endPoint": {
        "x": 126,
        "y": 36,
        "name": "Loading Zone"
      },
      "controlPoints": [
        {
          "x": 124,
          "y": 18
        }
      ],
      "heading": {
        "type": "linear",
        "startDeg": 90,
        "endDeg": 0
      },
      "color": "#8b5cf6",
      "locked": false,
      "waitAfterMs": 1000,
      "waitAfterName": "Loading wait \u00b7 intake ON"
    },
    {
      "id": "blue-left-flower-entry",
      "kind": "atomic",
      "name": "Left flower turn",
      "endPoint": {
        "x": 124,
        "y": 36,
        "name": "Left lane"
      },
      "controlPoints": [],
      "heading": {
        "type": "linear",
        "startDeg": 0,
        "endDeg": 90
      },
      "color": "#3b82f6",
      "locked": false
    },
    {
      "id": "blue-left-flower-lane",
      "kind": "atomic",
      "name": "Left flower lane",
      "endPoint": {
        "x": 124,
        "y": 96,
        "name": "Left flower lane end"
      },
      "controlPoints": [],
      "heading": {
        "type": "constant",
        "degrees": 90
      },
      "color": "#3b82f6",
      "locked": false
    },
    {
      "id": "blue-left-flower-approach",
      "kind": "atomic",
      "name": "Left flower approach",
      "endPoint": {
        "x": 126,
        "y": 96,
        "name": "Left flower"
      },
      "controlPoints": [],
      "heading": {
        "type": "linear",
        "startDeg": 90,
        "endDeg": 0
      },
      "color": "#3b82f6",
      "locked": false,
      "waitAfterMs": 1750,
      "waitAfterName": "Place 0.75 s, then collect 1 s"
    },
    {
      "id": "blue-rear-flower-turn",
      "kind": "atomic",
      "name": "Rear flower turn",
      "endPoint": {
        "x": 124,
        "y": 96,
        "name": "Rear lane"
      },
      "controlPoints": [],
      "heading": {
        "type": "linear",
        "startDeg": 0,
        "endDeg": 270
      },
      "color": "#06b6d4",
      "locked": false
    },
    {
      "id": "blue-rear-flower-curve",
      "kind": "atomic",
      "name": "Rear flower curve",
      "endPoint": {
        "x": 96,
        "y": 18,
        "name": "Rear flower"
      },
      "controlPoints": [
        {
          "x": 124,
          "y": 18
        }
      ],
      "heading": {
        "type": "linear",
        "startDeg": 270,
        "endDeg": 270
      },
      "color": "#06b6d4",
      "locked": false,
      "waitAfterMs": 1750,
      "waitAfterName": "Place 0.75 s, then collect 1 s"
    },
    {
      "id": "blue-near-hive-turn",
      "kind": "atomic",
      "name": "Near Hive turn",
      "endPoint": {
        "x": 124,
        "y": 32,
        "name": "Near Hive corner"
      },
      "controlPoints": [
        {
          "x": 124,
          "y": 18
        }
      ],
      "heading": {
        "type": "linear",
        "startDeg": 270,
        "endDeg": 89
      },
      "color": "#06b6d4",
      "locked": false
    },
    {
      "id": "blue-near-hive-curve",
      "kind": "atomic",
      "name": "Near Hive curve",
      "endPoint": {
        "x": 84.75,
        "y": 126,
        "name": "Near Hive standoff"
      },
      "controlPoints": [
        {
          "x": 124,
          "y": 130
        }
      ],
      "heading": {
        "type": "linear",
        "startDeg": 89,
        "endDeg": 270
      },
      "color": "#06b6d4",
      "locked": false,
      "waitAfterMs": 1500,
      "waitAfterName": "Near Hive shot \u00b7 1.5 s"
    },
    {
      "id": "blue-park",
      "kind": "atomic",
      "name": "Park \u00b7 nominal finish",
      "endPoint": {
        "x": 126,
        "y": 36,
        "name": "Human Player Loading Zone"
      },
      "controlPoints": [
        {
          "x": 124,
          "y": 130
        }
      ],
      "heading": {
        "type": "linear",
        "startDeg": 270,
        "endDeg": 0
      },
      "color": "#22c55e",
      "locked": false
    }
  ],
  "shapes": [],
  "sequence": [
    {
      "kind": "path",
      "lineId": "blue-garden-entry"
    },
    {
      "kind": "path",
      "lineId": "blue-garden-curve"
    },
    {
      "kind": "path",
      "lineId": "blue-garden-line"
    },
    {
      "kind": "path",
      "lineId": "blue-far-hive-approach"
    },
    {
      "kind": "path",
      "lineId": "blue-far-hive-curve"
    },
    {
      "kind": "path",
      "lineId": "blue-loading-zone"
    },
    {
      "kind": "path",
      "lineId": "blue-left-flower-entry"
    },
    {
      "kind": "path",
      "lineId": "blue-left-flower-lane"
    },
    {
      "kind": "path",
      "lineId": "blue-left-flower-approach"
    },
    {
      "kind": "path",
      "lineId": "blue-rear-flower-turn"
    },
    {
      "kind": "path",
      "lineId": "blue-rear-flower-curve"
    },
    {
      "kind": "path",
      "lineId": "blue-near-hive-turn"
    },
    {
      "kind": "path",
      "lineId": "blue-near-hive-curve"
    },
    {
      "kind": "path",
      "lineId": "blue-park"
    }
  ],
  "activePaths": [
    "blue-garden-entry",
    "blue-garden-curve",
    "blue-garden-line",
    "blue-far-hive-approach",
    "blue-far-hive-curve",
    "blue-loading-zone",
    "blue-left-flower-entry",
    "blue-left-flower-lane",
    "blue-left-flower-approach",
    "blue-rear-flower-turn",
    "blue-rear-flower-curve",
    "blue-near-hive-turn",
    "blue-near-hive-curve",
    "blue-park"
  ],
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
