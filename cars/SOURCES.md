# Car inputs and limitations

The [manifest](manifest.json) maps each root, wheel, upright, linkage, collision guide and tyre selector. Each asset directory contains a source description. The body and livery builders are procedural reconstructions, not scans or supplied factory drawings.

| Asset | Entry | Visible distinctions |
| --- | --- | --- |
| W09_44 | Hamilton | Silver and teal bodywork, cockpit, halo, narrow nose and raised suspension details |
| MCL33_14 | Alonso | Papaya and blue bodywork, early nose and slotted supports |
| VJM11_31 | Ocon | Pink bodywork, nose channels and mirror supports |
| RS18_27 | Hülkenberg | Yellow and black bodywork, air intake, sidepods and rear exhaust details |

The four bodies use the same estimated 3.725 m wheelbase, 1.628 m front track and 1.544 m rear track. Suspension pickups, overhangs and handling parameters are estimates. No claim is made that the configurations are individually measured. The dry and wet variants use a shared hub interface; the wet tyres do not establish the behaviour of a wet race car.

The geometric [rig exercise](../production/records/car-rigs.json) tests motion and attachment, not historical accuracy. The production [Newton audit](../production/records/newton_race.json) is a different test, using the steering and suspension travel of the dynamic cars.
