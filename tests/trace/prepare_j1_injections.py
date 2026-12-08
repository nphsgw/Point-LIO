"""Add J1 injections to a disposable copy of the B sources."""
from pathlib import Path
import sys


def replace(source, old, new):
    if source.count(old) != 1:
        raise ValueError(f'J1 injection anchor changed: {old.strip()}')
    return source.replace(old, new)


def prepare(root):
    offline = root / 'src/offline_main.cpp'
    mapping = root / 'src/laserMapping.cpp'
    inlet = offline.read_text()
    inlet = replace(inlet, '        while (reader.next(rec))', '''        const char* requested = std::getenv("POINTLIO_J1_INJECTION");
        const std::string injection = requested ? requested : "";
        const char* target = std::getenv("POINTLIO_J1_REC");
        const unsigned long clock_rec = target && *target ? std::stoul(target) : trace::NONE;
        bool skipped = false;
        while (reader.next(rec))''')
    inlet = replace(inlet, '                auto msg=to_imu(rec);', '''                if (!skipped && injection == "skip")
                {
                    skipped = true;
                    ++record_index;
                    continue;
                }
                auto msg=to_imu(rec);
                if (record_index == clock_rec && injection == "imu-clock")
                    msg->header.stamp += ros::Duration(0, 1000000);''')
    for conversion in ('to_livox', 'to_pointcloud2'):
        anchor = f'                auto msg={conversion}(rec);'
        inlet = replace(inlet, anchor, anchor + '''
                if (record_index == clock_rec && injection == "lidar-clock")
                    msg->header.stamp += ros::Duration(0, 1000000);''')

    loop = replace(mapping.read_text(), '#include "trace.h"', '#include "trace.h"\n#include <cstdlib>')
    loop = replace(loop, '                            predict_state_to_imu();', '''                            static const char* injection = std::getenv("POINTLIO_J1_INJECTION");
                            static bool swapped = false;
                            const bool swap_order = !swapped && injection && std::string(injection) == "order" &&
                                imu_next.header.stamp.toSec() > time_update_last;
                            if (!swap_order) predict_state_to_imu();''')
    update_end = '''                                    solve_time += omp_get_wtime() - solve_imu_start;
                                }
                            }
'''
    queue_pop = '                            imu_deque.pop_front();'
    loop = replace(loop, update_end + queue_pop, update_end + '''                            if (swap_order)
                            {
                                predict_state_to_imu();
                                swapped = true;
                            }
''' + queue_pop)
    offline.write_text(inlet)
    mapping.write_text(loop)


if __name__ == '__main__':
    prepare(Path(sys.argv[1]))
