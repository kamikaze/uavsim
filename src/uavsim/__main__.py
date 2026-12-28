from uavsim.map import run_map
from uavsim.sim_task import run_sim
from uavsim.stats_task import run_stats
from uavsim.uav_task import run_uav

if __name__ == '__main__':
    # Run a single-process app: Qt UI + asyncio tasks for sim/uav/stats.
    # FlightGear (fgfs) and the board are optional; the tasks wait for them.
    run_map(
        extra_tasks=[
            lambda: run_sim(host='127.0.0.1', port=5901),
            lambda: run_uav(serial_path=None),  # finds a PyBoard on USB; set serial_path for another port
            run_stats,
        ]
    )
