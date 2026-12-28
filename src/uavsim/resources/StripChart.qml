import QtQuick

// The last two minutes of a value, with its target as a thin line.
Item {
    id: chart

    property string title
    property string unit
    property int decimals: 0
    property real smallestRange: 10
    property var points: []  // [time, value, target or null]
    readonly property real span: 120

    implicitHeight: 96

    function add(time, value, target) {
        if (time === undefined || value === undefined)
            return  // FlightGear is still starting
        if (points.length && time < points[points.length - 1][0])
            points = []  // FlightGear has started again
        points.push([time, value, target ?? null])
        while (points[0][0] < time - span)
            points.shift()
        canvas.requestPaint()
    }

    function clear() {
        points = []
        canvas.requestPaint()
    }

    Text {
        id: label
        color: palette.windowText
        font.pixelSize: 12
        text: chart.unit ? chart.title + ", " + chart.unit : chart.title
    }

    Canvas {
        id: canvas
        anchors { top: label.bottom; left: parent.left; right: parent.right; bottom: parent.bottom; topMargin: 2 }

        onPaint: {
            const ctx = getContext("2d")
            ctx.reset()
            ctx.fillStyle = "#1e2430"
            ctx.fillRect(0, 0, width, height)
            const points = chart.points
            if (points.length < 2)
                return

            let low = Infinity, high = -Infinity
            for (const p of points) {
                low = Math.min(low, p[1], p[2] ?? p[1])
                high = Math.max(high, p[1], p[2] ?? p[1])
            }
            const extra = Math.max(chart.smallestRange - (high - low), (high - low) * 0.1) / 2
            low -= extra
            high += extra

            const end = points[points.length - 1][0]
            const x = t => width - (end - t) / chart.span * width
            const y = v => height - (v - low) / (high - low) * height

            for (const [index, colour, line] of [[2, "#f2a33c", 1], [1, "#5cc8ff", 1.5]]) {
                ctx.strokeStyle = colour
                ctx.lineWidth = line
                ctx.beginPath()
                let drawing = false
                for (const p of points) {
                    if (p[index] === null) {
                        drawing = false
                    } else if (drawing) {
                        ctx.lineTo(x(p[0]), y(p[index]))
                    } else {
                        ctx.moveTo(x(p[0]), y(p[index]))
                        drawing = true
                    }
                }
                ctx.stroke()
            }

            ctx.fillStyle = "#c8d0dc"
            ctx.font = "10px sans-serif"
            ctx.fillText(high.toFixed(chart.decimals), 4, 11)
            ctx.fillText(low.toFixed(chart.decimals), 4, height - 4)
        }
    }
}
