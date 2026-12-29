"""Problems the user can fix."""


class ConfigError(Exception):
    """A settings or data file is missing or wrong.

    The message is shown to the user as it is, so name the file and the setting.
    Every create_... function, and FlightModel.trim, may raise this.
    """
