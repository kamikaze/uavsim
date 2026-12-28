import QtQuick
import QtQuick.Controls
import QtQuick.Layouts
import QtLocation
import QtPositioning
import Qt5Compat.GraphicalEffects


ApplicationWindow {
    id: appWin

    readonly property var flight: backend.telemetry
    readonly property bool hasPosition: flight["latitude-deg"] !== undefined && flight["longitude-deg"] !== undefined
    readonly property var jetPos: hasPosition
        ? QtPositioning.coordinate(flight["latitude-deg"], flight["longitude-deg"]) : QtPositioning.coordinate()
    readonly property bool paused: flight["paused"] === true
    readonly property var board: backend.board

    // The flight plan while it is being changed. null shows the plan of the board.
    property var draft: null
    readonly property var shownPlan: draft
        ?? ({departure: backend.departure, waypoints: backend.route, arrival: backend.arrival})
    readonly property var shownRoute: shownPlan.waypoints
    // An empty runway means that there is none.
    readonly property bool hasDeparture: shownPlan.departure.name !== undefined
    readonly property bool hasArrival: shownPlan.arrival.name !== undefined
    readonly property var path: planPath()
    readonly property var progress: planProgress()
    readonly property color passedColor: draft ? "#f28c28" : "#2468d8"
    readonly property color nextColor: draft ? "#f28c28" : "#404040"
    readonly property color aheadColor: draft ? "#f28c28" : "#808080"
    readonly property var phases: ({
        "OFF": "Off, hold USR for 1 s to switch on",
        "TAKEOFF": "Take-off",
        "CLIMB": "Climbing out",
        "ROUTE": "On the route",
        "APPROACH": "Approach",
        "FLARE": "Touching down",
        "ROLLOUT": "Braking",
        "LANDED": "Landed",
        "GO ROUND": "Going around"
    })

    function value(name, decimals, factor = 1) {
        const number = flight[name]
        return number === undefined ? "–" : (number * factor).toFixed(decimals)
    }

    // How far a value that the board has worked out is from the true one
    function error(name, decimals, unit) {
        const number = backend.check[name]
        return number === undefined || number === null ? "–" : (number > 0 ? "+" : "") + number.toFixed(decimals) + unit
    }

    function parse(text) {
        return parseFloat(text.replace(",", "."))
    }

    readonly property var sensorNames: ({
        "imu": "Gyroscope, accelerometer",
        "compass": "Compass",
        "baro": "Barometer",
        "airspeed": "Airspeed",
        "height": "Height above ground",
        "gps": "GPS"
    })
    readonly property var failedSensors: backend.sensors.filter(sensor => sensor.fault).map(sensor => sensorNames[sensor.name])

    function showMessage(text) {
        messageText.text = text
        messageTimer.restart()
    }

    function changePlan(changes) {
        draft = Object.assign({}, shownPlan, changes)
    }

    function addWaypoint(position) {
        changePlan({waypoints: shownRoute.concat(
            [{latitude: position.latitude, longitude: position.longitude, height_m: null}])})
    }

    function changeWaypoint(index, changes) {
        changePlan({waypoints: shownRoute.map((point, i) => i === index ? Object.assign({}, point, changes) : point)})
    }

    function runwayStart(runway) {
        return QtPositioning.coordinate(runway.latitude, runway.longitude)
    }

    function runwayEnd(runway) {
        return QtPositioning.coordinate(runway.end_latitude, runway.end_longitude)
    }

    // From the runway to the waypoints and to the start of the last straight line to the landing runway
    function planPath() {
        const path = shownRoute.map(point => QtPositioning.coordinate(point.latitude, point.longitude))
        if (hasDeparture)
            path.unshift(runwayStart(shownPlan.departure), runwayEnd(shownPlan.departure))
        if (hasArrival) {
            const start = runwayStart(shownPlan.arrival)
            const course = start.azimuthTo(runwayEnd(shownPlan.arrival))
            path.push(start.atDistanceAndAzimuth(approachLength(), course + 180), start)
        }
        return path
    }

    // How much of the plan is behind the aircraft: the points of the path that it has passed, and where it is on the
    // line to the next one, or null when it is not on its way there.
    function planProgress() {
        const nothing = {passed: 0, position: null}
        const number = board.waypoint
        if (draft || number === undefined || !hasPosition)
            return nothing

        const phase = board.phase
        const waypoints = shownRoute.length
        const first = hasDeparture ? 2 : 0  // The path starts with both ends of the departure runway.

        // After a landing the aircraft may be put on the departure runway for the next flight.
        if (phase === "LANDED" && !(hasArrival && jetPos.distanceTo(runwayEnd(shownPlan.arrival)) < 5000))
            return nothing
        if (hasArrival && number > waypoints && (phase === "LANDED" || phase === "ROLLOUT"))
            return {passed: path.length, position: null}
        if (phase === "OFF")
            return number > 1 ? {passed: Math.min(first + number - 1, path.length), position: null} : nothing

        let next = first + number - 1
        if (hasDeparture && (phase === "TAKEOFF" || phase === "ROLLOUT"))
            next = 1
        else if (phase === "APPROACH" || phase === "FLARE")
            next = path.length - 1

        if (next < 1 || next >= path.length)
            return nothing

        const start = path[next - 1]
        const course = start.azimuthTo(path[next])
        const along = start.distanceTo(jetPos) * Math.cos((start.azimuthTo(jetPos) - course) * Math.PI / 180)
        const length = start.distanceTo(path[next])
        return {passed: next, position: start.atDistanceAndAzimuth(Math.min(Math.max(along, 0), length), course)}
    }

    function passedPath() {
        const points = path.slice(0, progress.passed)
        return progress.position ? points.concat([progress.position]) : points
    }

    function pathAhead() {
        if (progress.position)
            return [progress.position].concat(path.slice(progress.passed))
        return path.slice(Math.max(progress.passed - 1, 0))
    }

    // Like Pilot._way_in in firmware/board/pilot.py. Without a board it uses the usual values.
    function approachLength() {
        const setting = (name, usual) => backend.parameters.find(p => p.name === name)?.value ?? usual
        return setting("APPROACH_HEIGHT_M", 600) / Math.tan(setting("GLIDE_SLOPE", 3) * Math.PI / 180)
            + setting("APPROACH_LEVEL_M", 6000)
    }

    title: "UAVSim"
    width: 1280
    height: 800
    minimumWidth: 900
    minimumHeight: 600
    visible: true

    Plugin {
        id: osmPlugin
        name: "osm"

        // The maps that Qt offers by itself, for example its terrain map, need an API key.
        // The map of openstreetmap.org does not, but its rules ask for the app's name and allow no prefetching.
        PluginParameter { name: "osm.useragent"; value: "uavsim" }
        PluginParameter { name: "osm.mapping.providersrepository.disabled"; value: true }
        PluginParameter { name: "osm.mapping.custom.host"; value: "https://tile.openstreetmap.org/" }
        PluginParameter {
            name: "osm.mapping.custom.mapcopyright"
            value: "<a href='https://www.openstreetmap.org/copyright'>OpenStreetMap.org</a>"
        }
        PluginParameter {
            name: "osm.mapping.custom.datacopyright"
            value: "<a href='https://www.openstreetmap.org/copyright'>OpenStreetMap</a> contributors"
        }
        PluginParameter { name: "osm.mapping.prefetching_style"; value: "NoPrefetching" }
    }

    Timer {
        interval: 1000
        repeat: true
        running: true
        onTriggered: backend.refresh()
    }

    Connections {
        target: backend

        property real lastPoint: -1

        function onMessage(text) {
            appWin.showMessage(text)
        }

        function onTelemetry_changed() {
            if (!appWin.hasPosition)
                return

            flownTrack.add(appWin.jetPos)

            if (followSwitch.checked)
                map.center = appWin.jetPos

            // Five points per second are enough for the plots.
            const time = appWin.flight["elapsed-sec"]
            if (time < lastPoint || time - lastPoint >= 0.2) {
                lastPoint = time
                const hold = appWin.board.hold === true
                speedChart.add(time, appWin.flight["groundspeed-kt"], hold ? appWin.board.target_speed_kt : null)
                heightChart.add(time, (appWin.flight["altitude-ft"] ?? 0) * 0.3048, hold ? appWin.board.target_altitude_m : null)
                bankChart.add(time, appWin.flight["roll-deg"], hold ? appWin.board.target_bank_deg : null)
            }
        }
    }

    RowLayout {
        anchors.fill: parent
        spacing: 0

        Map {
            id: map

            Layout.fillWidth: true
            Layout.fillHeight: true
            plugin: osmPlugin
            center: QtPositioning.coordinate(56.88614457563706, 24.20416950429917)
            zoomLevel: 10

            function chooseType() {
                const found = supportedMapTypes.find(type => type.style === MapType.CustomMap)
                if (found)
                    activeMapType = found
            }

            onSupportedMapTypesChanged: chooseType()
            Component.onCompleted: chooseType()

            MapPolyline {
                id: flownTrack

                // Adds a point for every 100 m. A longer jump means that the aircraft was moved.
                function add(position) {
                    const length = pathLength()
                    if (length > 0) {
                        const moved = coordinateAt(length - 1).distanceTo(position)
                        if (moved < 100)
                            return
                        if (moved > 3000)
                            path = []
                    }
                    addCoordinate(position)
                    if (pathLength() > 5000)
                        removeCoordinate(0)
                }

                line.width: 2
                line.color: "#d02020"
            }

            MapPolyline {
                line.width: 3
                line.color: appWin.aheadColor
                path: appWin.pathAhead()
            }

            MapPolyline {
                line.width: 4
                line.color: appWin.passedColor
                path: appWin.passedPath()
            }

            MapItemView {
                model: [appWin.shownPlan.departure, appWin.shownPlan.arrival].filter(runway => runway.name !== undefined)

                delegate: MapPolyline {
                    required property var modelData

                    line.width: 7
                    line.color: "#303030"
                    path: [appWin.runwayStart(modelData), appWin.runwayEnd(modelData)]
                }
            }

            MapItemView {
                model: appWin.shownRoute

                delegate: MapQuickItem {
                    required property var modelData
                    required property int index

                    coordinate: QtPositioning.coordinate(modelData.latitude, modelData.longitude)
                    anchorPoint.x: 12
                    anchorPoint.y: 12

                    sourceItem: Rectangle {
                        readonly property bool passed: appWin.progress.passed > index + (appWin.hasDeparture ? 2 : 0)

                        width: 24
                        height: 24
                        radius: 12
                        color: passed ? appWin.passedColor
                            : appWin.board.waypoint === index + 1 ? appWin.nextColor : appWin.aheadColor
                        border.color: "white"
                        border.width: 2

                        Text {
                            anchors.centerIn: parent
                            color: "white"
                            font.pixelSize: 12
                            font.bold: true
                            text: index + 1
                        }
                    }
                }
            }

            // The label of the take-off is above its point and the one of the landing below, because both can be on one runway.
            component RunwayMarker: MapQuickItem {
                id: runwayMarker

                required property var runway
                required property string title
                required property bool above
                property bool passed: false
                property bool next: false
                readonly property color fill: passed ? appWin.passedColor : next ? appWin.nextColor : appWin.aheadColor

                visible: runway.name !== undefined
                coordinate: visible ? appWin.runwayStart(runway) : QtPositioning.coordinate(0, 0)
                anchorPoint.x: sourceItem.width / 2
                anchorPoint.y: above ? sourceItem.height - 7 : 7

                sourceItem: Item {
                    width: label.width
                    height: label.height + 18

                    Rectangle {
                        x: parent.width / 2 - 7
                        y: runwayMarker.above ? parent.height - 14 : 0
                        width: 14
                        height: 14
                        radius: 7
                        color: runwayMarker.fill
                        border.color: "white"
                        border.width: 2
                    }
                    Rectangle {
                        id: label
                        y: runwayMarker.above ? 0 : 18
                        width: labelText.implicitWidth + 16
                        height: 24
                        radius: 12
                        color: runwayMarker.fill
                        border.color: "white"
                        border.width: 2

                        Text {
                            id: labelText
                            anchors.centerIn: parent
                            color: "white"
                            font.pixelSize: 12
                            font.bold: true
                            text: runwayMarker.title + " " + (runwayMarker.runway.name ?? "")
                        }
                    }
                }
            }

            RunwayMarker {
                runway: appWin.shownPlan.departure
                title: "Take-off"
                passed: appWin.progress.passed > 0
                above: true
            }

            RunwayMarker {
                runway: appWin.shownPlan.arrival
                title: "Landing"
                passed: appWin.progress.passed === appWin.path.length
                above: false
                next: appWin.board.waypoint === appWin.shownRoute.length + 1
            }

            MapQuickItem {
                id: marker
                objectName: "marker"
                visible: appWin.hasPosition
                coordinate: appWin.jetPos
                anchorPoint.x: jetIcon.width / 2
                anchorPoint.y: jetIcon.height / 2
                transform: Rotation {
                    origin.x: jetIcon.width / 2
                    origin.y: jetIcon.height / 2
                    angle: appWin.flight["heading-deg"] ?? 0
                }

                sourceItem: Item {
                    Image {
                        id: jetIcon
                        source: "images/jet.png"
                    }

                    ColorOverlay {
                        anchors.fill: jetIcon
                        source: jetIcon
                        color: "#AAFF0000"
                    }
                }
            }

            // Qt 6 leaves panning and zooming to the application
            DragHandler {
                target: null
                onActiveChanged: if (active) followSwitch.checked = false
                onTranslationChanged: (delta) => map.pan(-delta.x, -delta.y)
            }

            WheelHandler {
                acceptedDevices: PointerDevice.Mouse | PointerDevice.TouchPad
                onWheel: (event) => {
                    const pos = point.position
                    const coordinate = map.toCoordinate(pos)
                    map.zoomLevel += event.angleDelta.y / 960
                    if (!followSwitch.checked)
                        map.alignCoordinateToPoint(coordinate, pos)
                }
            }

            PinchHandler {
                property var startCoordinate

                target: null
                grabPermissions: PointerHandler.TakeOverForbidden
                onActiveChanged: if (active) {
                    startCoordinate = map.toCoordinate(centroid.position)
                }
                onScaleChanged: (delta) => {
                    map.zoomLevel += Math.log2(delta)
                    map.alignCoordinateToPoint(startCoordinate, centroid.position)
                }
            }

            TapHandler {
                acceptedButtons: Qt.RightButton
                onTapped: (eventPoint) => {
                    mapMenu.position = map.toCoordinate(eventPoint.position)
                    mapMenu.popup()
                }
            }

            Menu {
                id: mapMenu

                property var position

                MenuItem {
                    objectName: "moveAircraft"
                    text: "Move aircraft here"
                    enabled: backend.simulator_connected
                    onTriggered: backend.act({
                        action: "position",
                        latitude: mapMenu.position.latitude,
                        longitude: mapMenu.position.longitude
                    })
                }
                MenuItem {
                    text: "Add waypoint here"
                    onTriggered: {
                        appWin.addWaypoint(mapMenu.position)
                        tabs.currentIndex = 3
                    }
                }
                MenuItem {
                    text: "Clear flown track"
                    onTriggered: flownTrack.path = []
                }
            }

            RowLayout {
                anchors { top: parent.top; left: parent.left; margins: 8 }

                Pane {
                    padding: 4
                    opacity: 0.92

                    RowLayout {
                        Switch {
                            id: followSwitch
                            text: "Follow aircraft"
                        }
                    }
                }
            }

            Rectangle {
                anchors { bottom: parent.bottom; horizontalCenter: parent.horizontalCenter; margins: 24 }
                visible: messageText.text !== ""
                color: "#e0303030"
                radius: 4
                width: messageText.width + 24
                height: messageText.height + 16

                Text {
                    id: messageText
                    anchors.centerIn: parent
                    color: "white"
                }

                Timer {
                    id: messageTimer
                    interval: 6000
                    onTriggered: messageText.text = ""
                }
            }
        }

        ColumnLayout {
            Layout.preferredWidth: 360
            Layout.maximumWidth: 360
            Layout.fillHeight: true
            spacing: 0

            // Status, on every tab
            GridLayout {
                Layout.margins: 10
                columns: 2
                columnSpacing: 10

                Label { text: "FlightGear" }
                Label {
                    font.bold: true
                    color: backend.simulator_connected ? "#20803c" : "#c02020"
                    text: !backend.simulator_connected ? "Not connected"
                        : appWin.paused ? "Paused" : "Connected, " + appWin.value("frame-rate", 0) + " frames/s"
                }
                Label { text: "Board" }
                Label {
                    objectName: "boardStatus"
                    font.bold: true
                    color: backend.board_status === "Connected" ? "#20803c" : "#c02020"
                    text: backend.board_status
                }
                Label { text: "Autopilot" }
                Label {
                    font.bold: true
                    text: appWin.board.hold === undefined ? "–" : appWin.board.low_speed ? "On, too slow"
                        : appWin.phases[appWin.board.phase] ?? appWin.board.phase
                }
            }

            TabBar {
                id: tabs
                Layout.fillWidth: true

                TabButton { text: "Monitor" }
                TabButton { text: "Experiment" }
                TabButton { text: "Board" }
                TabButton { text: "Flight plan" }
            }

            StackLayout {
                Layout.fillWidth: true
                Layout.fillHeight: true
                Layout.margins: 10
                currentIndex: tabs.currentIndex

                // Monitor
                ColumnLayout {
                    spacing: 8

                    GridLayout {
                        Layout.fillWidth: true
                        columns: 4
                        columnSpacing: 10

                        component Name: Label { opacity: 0.7 }
                        component Value: Label { font.bold: true; Layout.fillWidth: true }

                        Name { text: "Airspeed" }
                        Value { text: appWin.value("airspeed-kt", 0) + " kt" }
                        Name { text: "Ground speed" }
                        Value { text: appWin.value("groundspeed-kt", 0) + " kt" }
                        Name { text: "Height" }
                        Value { text: appWin.value("altitude-ft", 0, 0.3048) + " m" }
                        Name { text: "Above ground" }
                        Value { text: appWin.value("altitude-agl-ft", 0, 0.3048) + " m" }
                        Name { text: "Heading" }
                        Value { text: appWin.value("heading-deg", 0) + "°" }
                        Name { text: "Course" }
                        Value { text: appWin.value("track-deg", 0) + "°" }
                        Name { text: "Roll" }
                        Value { text: appWin.value("roll-deg", 1) + "°" }
                        Name { text: "Pitch" }
                        Value { text: appWin.value("pitch-deg", 1) + "°" }
                        Name { text: "Climb" }
                        Value { text: appWin.value("vertical-speed-fps", 1, 0.3048) + " m/s" }
                        Name { text: "Wind" }
                        Value { text: appWin.value("wind-from-heading-deg", 0) + "° " + appWin.value("wind-speed-kt", 0) + " kt" }
                        Name { text: "Throttle" }
                        Value { text: appWin.value("throttle", 0, 100) + " %" }
                        Name { text: "Elevator" }
                        Value { text: appWin.value("elevator", 2) }
                    }

                    GroupBox {
                        title: "How far the board's own values are off"
                        Layout.fillWidth: true

                        GridLayout {
                            anchors.fill: parent
                            columns: 4
                            columnSpacing: 10

                            Name { text: "Roll" }
                            Value { objectName: "rollError"; text: appWin.error("roll_error_deg", 1, "°") }
                            Name { text: "Pitch" }
                            Value { text: appWin.error("pitch_error_deg", 1, "°") }
                            Name { text: "Heading" }
                            Value { text: appWin.error("heading_error_deg", 1, "°") }
                            Name { text: "Position" }
                            Value { text: appWin.error("position_error_m", 0, " m").replace("+", "") }
                            Name { text: "Height" }
                            Value { text: appWin.error("height_error_m", 1, " m") }
                            Name { text: "Speed" }
                            Value { text: appWin.error("speed_error_kt", 1, " kt") }
                            Name { text: "Link delay" }
                            Value { text: appWin.error("delay_ms", 0, " ms").replace("+", "") }
                            Name { text: "Lost data" }
                            Value { text: backend.check["lost"] ?? "–" }
                            Label {
                                Layout.columnSpan: 4
                                Layout.fillWidth: true
                                visible: appWin.failedSensors.length > 0
                                wrapMode: Text.Wrap
                                font.bold: true
                                color: "#c02020"
                                text: "No usable data: " + appWin.failedSensors.join(", ")
                            }
                        }
                    }

                    StripChart {
                        id: speedChart
                        Layout.fillWidth: true
                        Layout.fillHeight: true
                        title: "Ground speed and target"
                        unit: "kt"
                    }
                    StripChart {
                        id: heightChart
                        Layout.fillWidth: true
                        Layout.fillHeight: true
                        title: "Height and target"
                        unit: "m"
                    }
                    StripChart {
                        id: bankChart
                        Layout.fillWidth: true
                        Layout.fillHeight: true
                        title: "Roll and target"
                        unit: "degrees"
                    }
                }

                // Experiment
                ScrollView {
                    id: experimentView
                    contentWidth: availableWidth

                    ColumnLayout {
                        width: experimentView.availableWidth - 12
                        spacing: 10

                        component NumberField: TextField {
                            property real lowest: 0
                            property real highest: 1000
                            readonly property real number: appWin.parse(text)

                            Layout.preferredWidth: 72
                            selectByMouse: true
                            validator: DoubleValidator { bottom: lowest; top: highest; notation: DoubleValidator.StandardNotation }
                        }

                        GroupBox {
                            title: "Weather"
                            enabled: backend.simulator_connected
                            Layout.fillWidth: true

                            GridLayout {
                                columns: 4

                                Label { text: "From" }
                                NumberField { id: windFrom; highest: 360; text: "270" }
                                Label { text: "degrees" }
                                Item { Layout.fillWidth: true }
                                Label { text: "Speed" }
                                NumberField { id: windSpeed; highest: 150; text: "20" }
                                Label { text: "kt" }
                                Item { Layout.fillWidth: true }
                                Label { text: "Turbulence" }
                                NumberField { id: turbulence; highest: 1; text: "0" }
                                Label { text: "0 to 1" }
                                Item { Layout.fillWidth: true }
                                Button {
                                    Layout.columnSpan: 2
                                    text: "Set wind"
                                    enabled: windFrom.acceptableInput && windSpeed.acceptableInput && turbulence.acceptableInput
                                    onClicked: backend.act({
                                        action: "wind",
                                        from_deg: windFrom.number,
                                        speed_kt: windSpeed.number,
                                        turbulence: turbulence.number
                                    })
                                }
                                Button {
                                    Layout.columnSpan: 2
                                    text: "FlightGear's weather"
                                    onClicked: backend.act({action: "own_weather"})
                                }
                            }
                        }

                        GroupBox {
                            title: "Aircraft"
                            enabled: backend.simulator_connected
                            Layout.fillWidth: true

                            GridLayout {
                                columns: 4

                                Label { text: "Height" }
                                NumberField { id: newHeight; highest: 20000; text: "3000" }
                                Label { text: "m" }
                                Button {
                                    text: "Set"
                                    enabled: newHeight.acceptableInput
                                    onClicked: backend.act({action: "altitude", altitude_m: newHeight.number})
                                }
                                Label { text: "Airspeed" }
                                NumberField { id: newSpeed; lowest: 30; text: "350" }
                                Label { text: "kt" }
                                Button {
                                    text: "Set"
                                    enabled: newSpeed.acceptableInput
                                    onClicked: backend.act({action: "speed", speed_kt: newSpeed.number})
                                }
                                Button {
                                    objectName: "pause"
                                    Layout.columnSpan: 4
                                    text: appWin.paused ? "Continue" : "Pause"
                                    onClicked: backend.act({action: "pause", on: !appWin.paused})
                                }
                            }
                        }

                        GroupBox {
                            title: "What the board flies by"
                            Layout.fillWidth: true

                            ColumnLayout {
                                anchors.fill: parent

                                ComboBox {
                                    objectName: "exact"
                                    Layout.fillWidth: true
                                    model: ["Exact values from FlightGear", "Simulated sensors"]
                                    currentIndex: backend.exact ? 0 : 1
                                    onActivated: {
                                        backend.act({action: "exact", on: currentIndex === 0})
                                        currentIndex = Qt.binding(() => backend.exact ? 0 : 1)
                                    }
                                }
                                Label {
                                    Layout.fillWidth: true
                                    wrapMode: Text.WordWrap
                                    text: backend.exact ? "The most precise flight. Sensor faults and errors have no effect."
                                                        : "Like a real aircraft with inexpensive sensors."
                                }
                            }
                        }

                        GroupBox {
                            title: "Faults"
                            Layout.fillWidth: true

                            GridLayout {
                                columns: 3

                                Repeater {
                                    model: backend.sensors

                                    RowLayout {
                                        id: sensorRow

                                        required property var modelData

                                        Layout.columnSpan: 3

                                        Label {
                                            Layout.preferredWidth: 170
                                            color: sensorRow.modelData.fault ? "#c02020" : palette.windowText
                                            text: appWin.sensorNames[sensorRow.modelData.name]
                                        }
                                        ComboBox {
                                            objectName: "sensor-" + sensorRow.modelData.name
                                            Layout.preferredWidth: 110
                                            enabled: sensorRow.modelData.simulated
                                            model: sensorRow.modelData.simulated ? ["Working", "Silent", "Frozen"] : ["Real"]
                                            currentIndex: sensorRow.modelData.simulated ? sensorRow.modelData.condition : 0
                                            onActivated: backend.set_sensor(sensorRow.modelData.name, currentIndex)
                                        }
                                    }
                                }
                                Label { text: "Sensor errors, times" }
                                NumberField {
                                    id: errorsField
                                    highest: 100
                                    text: backend.sensor_errors
                                    onAccepted: backend.act({action: "sensor_errors", scale: number})

                                    ToolTip.visible: hovered
                                    ToolTip.delay: 500
                                    ToolTip.text: "1 is typical, 0 is almost perfect"
                                }
                                Button {
                                    text: "Set"
                                    enabled: errorsField.acceptableInput
                                    onClicked: backend.act({action: "sensor_errors", scale: errorsField.number})
                                }
                                Label { text: "Sensor delay" }
                                NumberField {
                                    id: delayField
                                    highest: 10
                                    text: backend.delay
                                    onAccepted: backend.act({action: "delay", seconds: number})
                                }
                                Button {
                                    text: "Set, s"
                                    enabled: delayField.acceptableInput
                                    onClicked: backend.act({action: "delay", seconds: delayField.number})
                                }

                                Repeater {
                                    model: ["engine-running", "engine-2-running"]

                                    CheckBox {
                                        required property var modelData
                                        required property int index

                                        Layout.columnSpan: 3
                                        visible: appWin.flight[modelData] !== undefined
                                        text: "Engine " + (index + 1) + " off"
                                        checked: appWin.flight[modelData] === false
                                        onToggled: {
                                            backend.act({action: "engine", index: index, running: !checked})
                                            checked = Qt.binding(() => appWin.flight[modelData] === false)
                                        }
                                    }
                                }
                            }
                        }

                        GroupBox {
                            title: "Scenarios"
                            Layout.fillWidth: true

                            ColumnLayout {
                                anchors.fill: parent

                                RowLayout {
                                    ComboBox {
                                        id: scenarioBox
                                        Layout.fillWidth: true
                                        model: backend.scenarios
                                        enabled: !backend.playing
                                    }
                                    Button {
                                        text: backend.playing ? "Stop" : "Play"
                                        enabled: backend.playing || (scenarioBox.currentText !== "" && !backend.recording)
                                        onClicked: backend.playing
                                            ? backend.stop_scenario() : backend.play_scenario(scenarioBox.currentText)
                                    }
                                }
                                Button {
                                    visible: !backend.recording
                                    enabled: backend.simulator_connected && !backend.playing
                                    text: "Record a new scenario"
                                    onClicked: backend.record_scenario()
                                }
                                RowLayout {
                                    visible: backend.recording

                                    TextField {
                                        id: scenarioName
                                        Layout.fillWidth: true
                                        placeholderText: "Name"
                                    }
                                    Button {
                                        text: "Save"
                                        enabled: scenarioName.text.trim() !== ""
                                        onClicked: backend.save_scenario(scenarioName.text)
                                    }
                                    Button {
                                        text: "Discard"
                                        onClicked: backend.discard_scenario()
                                    }
                                }
                                Label {
                                    Layout.fillWidth: true
                                    wrapMode: Text.Wrap
                                    opacity: 0.7
                                    text: backend.recording
                                        ? "Recording. Everything that you change now becomes part of the scenario."
                                        : "A scenario starts from the present flight and repeats your changes."
                                }
                            }
                        }
                    }
                }

                // Board settings
                ColumnLayout {
                    Label {
                        Layout.fillWidth: true
                        wrapMode: Text.Wrap
                        text: backend.parameters.length
                            ? "Press Enter to send a value. It lasts until the board restarts. Changed values are bold."
                            : "The settings appear when a board is connected."
                    }

                    ListView {
                        Layout.fillWidth: true
                        Layout.fillHeight: true
                        clip: true
                        model: backend.parameters
                        ScrollBar.vertical: ScrollBar {}

                        delegate: RowLayout {
                            id: parameterRow

                            required property var modelData
                            readonly property bool changed: modelData.value !== modelData.default

                            width: ListView.view.width - 12

                            Label {
                                Layout.fillWidth: true
                                elide: Text.ElideRight
                                font.pixelSize: 12
                                font.bold: parameterRow.changed
                                text: parameterRow.modelData.name
                            }
                            TextField {
                                id: parameterField
                                Layout.preferredWidth: 90
                                selectByMouse: true
                                placeholderText: "current"
                                text: parameterRow.modelData.value ?? ""
                                onAccepted: backend.set_parameter(parameterRow.modelData.name, text)

                                ToolTip.visible: hovered
                                ToolTip.delay: 500
                                ToolTip.text: "From " + parameterRow.modelData.lowest + " to " + parameterRow.modelData.highest
                                    + ", normally " + (parameterRow.modelData.default ?? "the value when the autopilot is switched on")
                            }
                        }
                    }

                    Button {
                        text: "Restore defaults"
                        enabled: backend.parameters.some(parameter => parameter.value !== parameter.default)
                        onClicked: backend.restore_defaults()
                    }
                }

                // Flight plan
                ColumnLayout {
                    component RunwayRow: RowLayout {
                        id: runwayRow

                        required property string kind  // "departure" or "arrival"
                        required property string title
                        readonly property var runway: appWin.shownPlan[kind]
                        readonly property bool chosen: runway.name !== undefined

                        Layout.fillWidth: true

                        Label { text: runwayRow.title }
                        Label {
                            Layout.fillWidth: true
                            font.bold: true
                            text: runwayRow.chosen ? runwayRow.runway.name : "none"
                        }
                        Button {
                            text: "Choose"
                            onClicked: runwayDialog.choose(runwayRow.kind)
                        }
                        ToolButton {
                            text: "✕"
                            enabled: runwayRow.chosen
                            onClicked: appWin.changePlan({[runwayRow.kind]: {}})
                        }
                    }

                    Label {
                        Layout.fillWidth: true
                        wrapMode: Text.Wrap
                        text: appWin.draft ? "Not sent yet. The board still flies the old plan."
                            : "Right-click the map to add a waypoint. An empty height keeps the height before it."
                    }

                    RunwayRow {
                        kind: "departure"
                        title: "Take-off from"
                    }
                    Button {
                        objectName: "placeOnRunway"
                        Layout.fillWidth: true
                        text: "Put the aircraft on this runway"
                        enabled: backend.simulator_connected && appWin.hasDeparture
                        onClicked: backend.place_on_runway(appWin.shownPlan.departure)
                    }

                    ListView {
                        Layout.fillWidth: true
                        Layout.fillHeight: true
                        clip: true
                        model: appWin.shownRoute
                        ScrollBar.vertical: ScrollBar {}

                        delegate: RowLayout {
                            id: waypointRow

                            required property var modelData
                            required property int index

                            width: ListView.view.width - 12

                            Label {
                                Layout.fillWidth: true
                                text: (waypointRow.index + 1) + ".  " + waypointRow.modelData.latitude.toFixed(4)
                                    + ", " + waypointRow.modelData.longitude.toFixed(4)
                            }
                            TextField {
                                Layout.preferredWidth: 72
                                placeholderText: "height"
                                text: waypointRow.modelData.height_m ?? ""
                                validator: DoubleValidator { bottom: 0; top: 20000; notation: DoubleValidator.StandardNotation }
                                onEditingFinished: {
                                    const height = text === "" ? null : appWin.parse(text)
                                    if (height !== (waypointRow.modelData.height_m ?? null))
                                        appWin.changeWaypoint(waypointRow.index, {height_m: height})
                                }
                            }
                            Label { text: "m" }
                            ToolButton {
                                text: "✕"
                                onClicked: appWin.changePlan({
                                    waypoints: appWin.shownRoute.filter((_, i) => i !== waypointRow.index)
                                })
                            }
                        }
                    }

                    RunwayRow {
                        kind: "arrival"
                        title: "Landing on"
                    }

                    RowLayout {
                        Button {
                            text: "Send to board"
                            enabled: appWin.draft !== null && backend.parameters.length > 0
                                && (appWin.shownRoute.length > 0 || appWin.hasArrival)
                            onClicked: {
                                backend.send_plan(appWin.draft.waypoints, appWin.draft.departure, appWin.draft.arrival)
                                appWin.draft = null
                            }
                        }
                        Button {
                            text: "Undo changes"
                            enabled: appWin.draft !== null
                            onClicked: appWin.draft = null
                        }
                    }
                }
            }
        }
    }

    Dialog {
        id: runwayDialog

        property string kind: "departure"
        property var airport: null

        function choose(newKind) {
            kind = newKind
            airport = null
            airportField.text = ""
            open()
            airportField.forceActiveFocus()
        }

        objectName: "runwayDialog"
        title: kind === "departure" ? "Runway for the take-off" : "Runway for the landing"
        modal: true
        anchors.centerIn: parent
        width: 420
        height: 460
        standardButtons: Dialog.Cancel

        ColumnLayout {
            anchors.fill: parent

            TextField {
                id: airportField
                Layout.fillWidth: true
                placeholderText: "Airport code or name, for example EVRA"
                selectByMouse: true
                onTextEdited: runwayDialog.airport = null
            }
            Label {
                Layout.fillWidth: true
                wrapMode: Text.Wrap
                text: runwayDialog.airport
                    ? runwayDialog.airport.name + ". The number is the direction, 18 means 180°."
                    : airportField.text.trim().length < 2 ? "Type at least two letters."
                    : airportList.count ? "Choose an airport." : "No airport found."
            }
            ListView {
                id: airportList
                Layout.fillWidth: true
                Layout.fillHeight: true
                clip: true
                visible: runwayDialog.airport === null
                model: backend.find_airports(airportField.text)
                ScrollBar.vertical: ScrollBar {}

                delegate: ItemDelegate {
                    required property var modelData

                    width: ListView.view.width
                    text: modelData.ident + "  " + modelData.name
                    onClicked: runwayDialog.airport = modelData
                }
            }
            ListView {
                Layout.fillWidth: true
                Layout.fillHeight: true
                clip: true
                visible: runwayDialog.airport !== null
                model: runwayDialog.airport ? backend.runways(runwayDialog.airport.ident) : []
                ScrollBar.vertical: ScrollBar {}

                delegate: ItemDelegate {
                    required property var modelData

                    width: ListView.view.width
                    text: modelData.text
                    onClicked: {
                        const kind = runwayDialog.kind
                        const runway = backend.runway(runwayDialog.airport.ident, modelData.name, kind === "arrival")
                        appWin.changePlan({[kind]: runway})
                        map.center = appWin.runwayStart(runway)
                        runwayDialog.close()
                    }
                }
            }
        }
    }
}
