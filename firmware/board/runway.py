"""A runway as a line on the ground: how far along it and how far beside it. No hardware here."""

from math import atan2, cos, degrees, pi, radians, sin, sqrt

EARTH_RADIUS_M = 6371000
METRES_PER_MINUTE = EARTH_RADIUS_M * pi / 180 / 60


def split(angle):
    """Turns signed degrees into whole degrees and minutes, both with the sign."""
    whole = int(angle)
    return whole, (angle - whole) * 60


def signed(angle):
    """The same from (degrees, minutes, half) in link.parse_angle."""
    sign = -1 if angle[2] in 'SW' else 1
    return sign * angle[0], sign * angle[1]


class Runway:
    """Made from (name, latitude, longitude, elevation, latitude, longitude, elevation).

    The first point is where the runway starts for this direction, the second where it ends. Positions in
    this class are metres past the start and metres to the right of the centre line.
    """

    def __init__(self, name, lat, lon, elevation, end_lat, end_lon, end_elevation):
        self.name = name
        self.elevation = elevation
        self.end_elevation = end_elevation
        self.lat = lat
        self.lon = lon
        self._lat = split(lat)
        self._lon = split(lon)
        north, east = self._offset(split(end_lat), split(end_lon))
        self.length = sqrt(north * north + east * east)
        self.course = degrees(atan2(east, north)) % 360
        self._north = cos(radians(self.course))
        self._east = sin(radians(self.course))

    def _offset(self, lat, lon):
        """Metres to the north and to the east of the start."""
        # Degrees and minutes apart, because the board's 32-bit floats hold a position only to about half a metre.
        north = (lat[0] - self._lat[0]) * 60 + (lat[1] - self._lat[1])
        whole = (lon[0] - self._lon[0] + 180) % 360 - 180
        east = whole * 60 + (lon[1] - self._lon[1])
        middle = self.lat + north / 120
        return north * METRES_PER_MINUTE, east * METRES_PER_MINUTE * cos(radians(middle))

    def locate(self, lat, lon):
        """Metres past the start and metres to the right, for a position from link.parse_angle."""
        return self._turned(*self._offset(signed(lat), signed(lon)))

    def place(self, lat, lon):
        """The same for decimal degrees, which are less exact on the board."""
        return self._turned(*self._offset(split(lat), split(lon)))

    def _turned(self, north, east):
        return north * self._north + east * self._east, east * self._north - north * self._east

    def point(self, along, right):
        """The latitude and longitude of a place given in metres."""
        north = along * self._north - right * self._east
        east = along * self._east + right * self._north
        lat = self.lat + north / METRES_PER_MINUTE / 60
        middle = (self.lat + lat) / 2
        lon = self.lon + east / (METRES_PER_MINUTE * cos(radians(middle))) / 60
        return lat, (lon + 180) % 360 - 180

    def height(self, along):
        """The elevation of the runway at this distance, or of its nearest end."""
        share = min(1, max(0, along / self.length))
        return self.elevation + share * (self.end_elevation - self.elevation)
