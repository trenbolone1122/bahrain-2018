// Bahrain road surface and ground. Owner: track_artist. Frame, widths and heights are in bh_track.h.
//
// Measured: road centre and widths, mapped grass, walls and other circuit layouts (OpenStreetMap contributors, ODbL).
// Read from the clip: greens beside the straight, grass outside Turns 2 and 3, sand edges between Turns 3 and 4.
// Authored: run-off at Turns 4, 14 and 15, link road widths, tone variation and all heights south of y = -190.
//
// Four sheets, offset down from ground(): road 0, grass 4 mm, run-off asphalt 8 mm, bare ground 12 mm.
#include "bh_track.h"
#include <vector>
namespace bh {
namespace {
struct P { float x, y; };
using Poly = std::vector<P>;
const Poly GREEN[] = {   // mapped grass, OpenStreetMap
    {{-220.7,-151},{-219,-151.5},{-217.2,-151.9},{-215.4,-152},{-213.6,-152},{-168.1,-152},{-164.7,-152},{-161.4,-151.4},{-158.3,-150.1},{-155.6,-148.3},{-153.2,-146.1},{-122.1,-115.4},{-121.8,-113.5},{-122,-111.5},{-122.8,-109.9},{-124,-108.5},{-153.1,-108.9},{-153.2,-127.6},{-154,-130.3},{-155.4,-132.1},{-157.4,-133.4},{-159.6,-134},{-161.9,-133.9},{-164.1,-133.1},{-166.1,-132},{-167.4,-130},{-167.9,-127.4},{-168.4,-108.9},{-178.1,-108.6},{-178.5,-134.2},{-243,-134},{-243.4,-108.8},{-298.5,-109.2},{-295.5,-113.5},{-292,-117.4},{-288.1,-120.8},{-283.7,-123.5},{-274.7,-128.4},{-265.4,-132.8},{-255,-137.2},{-244.4,-140.9},{-225.7,-147.7},{-226,-148.5}},
    {{-97,-108.8},{-99.6,-109.3},{-102.1,-110.3},{-104.3,-111.7},{-106.3,-113.4},{-143.2,-149.7},{-143.7,-150.1},{-144,-150.7},{-144.2,-151.4},{-144.2,-152.1},{-88.2,-152},{-88.4,-108.7}},
    {{620.2,-169.6},{615.3,-174.6},{644.7,-186.5},{646,-182.8},{646.2,-182},{646.1,-181.1},{645.8,-180.3},{645.4,-179.6},{642,-175.3},{639,-170.8},{636.5,-165.9},{634.1,-160.3},{631.3,-154.6},{627.6,-148.1},{625.9,-148.1},{626.3,-155.7},{626.2,-158.3},{625.7,-160.9},{624.8,-163.3},{623.6,-165.6},{622.1,-167.7}},
    {{683.9,-103.4},{726.1,-82.6},{725.8,-81.8},{725.8,-81},{726,-80.4},{726.5,-79.9},{757.7,-65.5},{774.9,-56.1},{787.8,-48},{807.2,-34},{807.4,-33.6},{807.5,-33.1},{807.4,-32.7},{807.1,-32.3},{807,-32.2},{807.1,-32},{807.2,-31.9},{807.3,-31.9},{808.6,-31.2},{809.8,-30.4},{810.9,-29.1},{811.8,-27.8},{812.5,-26.8},{813,-26.1},{813.2,-25.8},{813.3,-25.5},{813.3,-25.2},{813.3,-24.9},{813.1,-24.4},{812.9,-24.1},{812.6,-23.9},{812.3,-23.8},{811.9,-23.8},{808.7,-25.6},{806.1,-27.3},{803.2,-28.7},{713.2,-72},{710.1,-73.5},{706.9,-75.1},{703.6,-76.4},{700.2,-77.4},{686.1,-80.1},{684.2,-80.3},{682.5,-81.3},{681.4,-82.7},{679.9,-87.2},{679.3,-89.3},{679.1,-91.5},{679.2,-93.8},{679.7,-96.1},{681.9,-102.6},{682.1,-103.3},{682.7,-103.7},{683.3,-103.7}},
    {{509.5,-236},{510.8,-236.3},{511.8,-237.2},{512.2,-238.6},{511.9,-239.9},{511,-240.9},{509.7,-241.4},{474.6,-246.9},{475,-255.6},{468.4,-257.3},{467.4,-257.5},{466.7,-257.8},{466.1,-258.3},{465.4,-259},{463.2,-261.6},{462.4,-262.3},{461.4,-262.6},{458.9,-263.2},{459,-262.5},{459.1,-262},{459,-261.5},{458.7,-260.8},{458.5,-260.1},{458.4,-259.4},{458.6,-258.6},{463.6,-246.3},{466.8,-243.2},{465.4,-241.6},{466,-240.8},{464.6,-238.6},{465.4,-237.9},{466.4,-237.4},{467.5,-237.1},{468.7,-237.2}},
    {{-165.5,-30.8},{-165.5,-35.5},{-93.3,-35.3},{-93.2,-21.5},{-105.5,-19.4},{-117.9,-17.9},{-130,-16.9},{-142.1,-16.8},{-154.2,-17},{-204,-17.7},{-211.6,-18.8},{-219.1,-20.4},{-226.9,-22.7},{-237.5,-26.7},{-183.5,-25.8},{-183.5,-21.9},{-178,-21.8},{-165.6,-21.8}},
    {{492.4,-96.7},{492.4,-102},{492.6,-105.8},{492.9,-108.5},{500,-108.2},{499.8,-102.1},{500.3,-39},{501.5,-25.3},{511.8,-24.9},{511.9,-32},{527.7,-31.7},{527.5,-52.2},{531.9,-51.9},{536.3,-52.5},{540.4,-53.9},{544,-55.9},{547.1,-58.4},{549.8,-61.5},{552,-65.8},{553.7,-70.5},{556.2,-67.8},{559.1,-65.6},{562.3,-64},{566.2,-62.8},{570.1,-62.4},{574.1,-62.7},{578,-63.8},{581.3,-65.3},{584.3,-67.4},{587,-69.9},{589.6,-73.4},{591.4,-77.4},{592.5,-81.7},{592.7,-84.7},{592.5,-87.7},{591.7,-91.3},{590.2,-94.7},{591.9,-103},{593.9,-99},{595.5,-94.9},{596.4,-90.5},{596.8,-86},{596.7,-81.4},{595.9,-76.9},{594.1,-71.8},{591.7,-66.9},{588.9,-62.5},{585.7,-58.6},{582,-55},{576.6,-50.6},{567.6,-44.6},{558.2,-39.3},{549.9,-35.3},{541.4,-31.8},{499.4,-15.6},{499.6,-26.1},{498.9,-35.7},{495.5,-59.8}},
    {{560.6,-115.4},{558,-112.4},{556.3,-109.7},{555,-106.7},{554.2,-103.4},{553.7,-100.6},{550.8,-104.5},{549.7,-104},{548.1,-106.5},{546,-108.7},{543.7,-110.5},{540.4,-112.4},{536.8,-113.5},{533.1,-114},{527.2,-113.9},{533.4,-115.9},{539.8,-116.9},{544.3,-117.1},{548.8,-116.8},{555.4,-115.9}},
    {{518.8,-118},{515,-116.1},{511.7,-115.4},{506.4,-114.4},{522.4,-146.8},{523.9,-145.5},{524.5,-146.1},{538.9,-140.8},{538.9,-139.4},{546.6,-136.6},{554.5,-133.2},{559.4,-131.2},{564.1,-128.9},{569.6,-125.7},{575.2,-122.3},{578.7,-119.6},{584.3,-115.3},{589.6,-110},{592.7,-106},{591.5,-105.1},{588.4,-108.8},{583,-114.4},{577.4,-119.1},{573.6,-121.8},{568.4,-124.4},{562.8,-126.6},{557.1,-128.1},{551.6,-128.7},{546.1,-128.6},{540.6,-127.9},{534.7,-126.4},{529.8,-124.5},{522.9,-120.8}},
    {{421.9,-242.9},{410.1,-239.7},{406.5,-238.7},{407,-226.6},{398.4,-224.8},{389.7,-223.6},{382.6,-223.1},{375.5,-223},{286.2,-220.7},{285,-220.6},{283.8,-221},{282.8,-221.9},{282.3,-223.2},{281.7,-224.3},{280.8,-225.1},{279.5,-225.8},{278,-225.9},{276.5,-225.6},{275.6,-225.2},{274.7,-224.5},{273.9,-223.6},{273.4,-222.5},{235.5,-220.2},{235.4,-226.9},{254.7,-233.5},{259.6,-235.4},{264.8,-236.6},{268.6,-237.2},{272.4,-237.4},{274.5,-237.3},{276.6,-237.7},{278.5,-238.5},{280.3,-239.6},{281.2,-240.7},{282,-242.4},{282.6,-243.1},{283.4,-243.7},{284.5,-244.1},{285.7,-244.2},{310.4,-248.3},{329.2,-249.3},{352.9,-252.6},{354.8,-227.6},{393.6,-230.3},{392.7,-244.9},{396,-245.2},{395.1,-254.8},{430.5,-259.7},{432,-259.9},{433.5,-260.4},{434.6,-261.3},{435.6,-262.6},{437.2,-264.2},{438.8,-265.1},{441.5,-266},{444.2,-266.3},{447.1,-251.5},{447.4,-247.5},{446.9,-243.5},{446.2,-240.8},{445.1,-238.3},{442.7,-236.5},{430.6,-232.7},{425.4,-242.1},{424.7,-242.7},{423.9,-243.1},{422.9,-243.2}},
    {{465,-27.6},{465.4,-20.4},{465.3,-19.3},{464.6,-18.6},{463.6,-18.4},{462.7,-18.5},{427.1,-23.6},{427.3,-27.4}},
    {{817,-732.8},{817.5,-733.5},{827.6,-746.5},{824.7,-746.6},{821.7,-746.8},{818.9,-747.3},{816,-748.1},{814.7,-745.9},{814.1,-745.4},{813.4,-745.1},{812.6,-745.1},{811.9,-745.2},{808.4,-746.1},{805.1,-747.1},{802.1,-748.3},{799.2,-749.8},{794.1,-753.3},{794,-751.8},{770.3,-754.3},{769.6,-737.5},{765.3,-737},{761.2,-735.7},{757.5,-733.9},{754,-731.5},{750.8,-728.8},{748.7,-726.4},{746.4,-727.7},{744.8,-728.5},{745.9,-731.1},{743.9,-731.6},{742.9,-728.6},{737,-730.7},{732.8,-733.2},{728.9,-736.3},{723.5,-728.9},{727.5,-725.3},{732,-722.4},{736.9,-720.2},{742,-718.7},{745.1,-725.5},{748.2,-723.4},{745.5,-718.7},{745.1,-717.7},{744.8,-716.8},{744.7,-715.9},{744.6,-714.9},{744.5,-714.1},{744.3,-713.1},{744.1,-712.4},{744.1,-711.6},{743.8,-710.4},{743.4,-709.3},{742.8,-708.2},{742.1,-696.3},{741.2,-696.3},{741.1,-693.4},{741.9,-693.4},{742.3,-686.4},{742.3,-685.9},{742.4,-685.5},{742.7,-685.1},{743,-684.9},{743.2,-684.6},{743.2,-684.3},{743.1,-684},{743,-683.8},{742.3,-683.2},{742.1,-682.9},{741.9,-682.6},{741.9,-682.3},{741.9,-682},{742.4,-678.4},{742.8,-678.3},{743.2,-678.2},{743.5,-678},{743.8,-677.7},{744.4,-676.9},{744.6,-677},{744.9,-677.1},{744.5,-678.7},{744.3,-680.4},{744.1,-682.1},{744,-683.8},{744,-684.2},{744.1,-684.6},{744.4,-684.9},{744.8,-685.1},{745.2,-685.4},{745.5,-685.7},{745.6,-686.2},{745.6,-686.6},{745.6,-690.5},{745.5,-691.4},{745.2,-692.1},{744.7,-692.8},{744,-693.2},{743.2,-693.4},{743.2,-696.3},{744.8,-696.3},{745.5,-696.4},{746.1,-696.7},{746.5,-697.3},{746.8,-698},{747.4,-699.4},{748.3,-700.7},{749.6,-701.9},{750.7,-702.7},{751.4,-703.1},{752.2,-703.9},{752.6,-704.7},{753,-705.9},{753.2,-706.9},{753.2,-707.9},{752.8,-708.8},{751.3,-713.3},{750.7,-715.9},{750.9,-718.6},{752.1,-721},{753.8,-722.9},{756.3,-725.2},{759.2,-727.1},{763.2,-728.8},{767,-729.8},{769,-730.4},{769.3,-730.6},{769.4,-730.8},{769.4,-731.1},{769.3,-731.4},{769.1,-732.1},{769,-732.7},{769,-733.3},{769.2,-733.8},{769.5,-734.3},{769.7,-734.7},{769.8,-735.1},{769.8,-735.5},{769.7,-735.9},{772.1,-736.1},{778.6,-736.6},{785,-736.7},{791.5,-736.6},{797.9,-736.1},{804.3,-735.3},{810.7,-734.2}},
    {{703.4,-519.9},{704,-520.3},{704.5,-520.6},{705,-520.5},{705.4,-520.1},{705.4,-519.6},{702.1,-489.8},{701.8,-489.1},{701.2,-488.9},{700.6,-489.2},{700.4,-489.8},{695.8,-519.1},{695.7,-519.8},{696.2,-520.3},{696.7,-520.4},{697.2,-520.2},{698.3,-519.6},{699.6,-519.3},{700.9,-519.2},{702.2,-519.5}}};
const Poly LOOPS[] = {   // centre lines of the rest of the lap, the other layouts and the drag strip, OpenStreetMap
    {{-59.1,-709},{-63.8,-706.7},{-68.1,-703.7},{-72.8,-699.8},{-80.9,-692.1},{-88.2,-683.7},{-93.2,-677.1},{-97.8,-670.2},{-264.3,-398.6},{-397.6,-182.6}},
    {{54.2,-459.9},{61.8,-464.4},{68.9,-469.5},{76.8,-475.9},{84,-483},{161,-563.7},{169.9,-574.1},{178.3,-585},{186.2,-596.5},{193.5,-608.4},{200.2,-620.6},{206.2,-633.3},{220.6,-677.8}},
    {{41,-764.6},{38.4,-762.2},{36.2,-759.3},{34.8,-756},{34.1,-752.4},{34.2,-748.8},{35,-745.2},{36.6,-742},{38.8,-739.1},{47.5,-732},{59.4,-723.2},{68.1,-716.4},{76.3,-709.1},{84.1,-701.3},{91,-693.6},{97.5,-685.5},{104.4,-675.9},{110.5,-665.7},{114,-659},{117.2,-652.1},{118.9,-647.4},{121.1,-642.9},{123.3,-639.5},{125.7,-636.3},{129.2,-632.9},{133.3,-630},{137.7,-627.9},{142.4,-626.4},{147.6,-625.6},{152.9,-625.8},{158.3,-627.3},{163.6,-629.3},{168.6,-632},{174.2,-635.9},{197.2,-656.8},{220.6,-677.8}},
    {{220.6,-677.8},{223.2,-680.3},{226.2,-682.4},{229.5,-683.8},{233,-684.7},{237.1,-684.9},{241.1,-684.3},{259.7,-677.8},{277.6,-673.5},{293.1,-670.2},{308.7,-667.7},{323.5,-666.2},{338.3,-665.5},{349.7,-665.5},{373.4,-664.8},{387.2,-663.5},{392.4,-662.2},{397.3,-660.1},{401.8,-657.3},{405.8,-653.8},{409.1,-650},{411.8,-645.6},{413.8,-641},{415.2,-636.1},{415.7,-631},{417,-608.3}},
    {{534,-175.3},{382.5,-175.7},{-387.1,-175.7}},
    {{-198.2,-167.9},{534.6,-166.4}},
    {{695,-261},{690.6,-261.9},{686.1,-262.2},{681.5,-262.1},{677.2,-261.4},{673,-260.3},{641.8,-248},{608.7,-234.5},{559.1,-213.9}},
    {{518,-4.8},{580.9,-36.6},{587.1,-40.1},{592.8,-44.4},{597.9,-49.4},{602.3,-55.1},{605.8,-61.4},{608.3,-67.5},{610,-73.9},{610.9,-80.5},{611.1,-87.1},{610.2,-93.7},{608.8,-99},{606.7,-104.1},{604,-108.8},{600.7,-113.2},{562.8,-151.5},{548.3,-161.7},{543.9,-164},{539.2,-165.5},{534.6,-166.4}},
    {{553.4,-751.8},{511.3,-731.1},{504.7,-728.3},{497.7,-726.4},{490.5,-725.4},{483.3,-725.4},{475.8,-726.3},{468.4,-728.2},{461.3,-731.2},{344.7,-799.2},{335.4,-803.8},{325.8,-807.7},{315,-811.3},{303.8,-814},{292.6,-815.8},{281.2,-816.8},{269.8,-816.9},{258.4,-816},{247.1,-814.3},{236,-811.8},{226.7,-808.7},{214.9,-804.2},{204.9,-799.4},{195.4,-793.8},{186.3,-787.5},{167.6,-771.2},{164.5,-768.3},{160.9,-765.9},{157.1,-764.2},{153,-763.1},{148.2,-762.6},{143.5,-763.1},{138.9,-764.4},{134.7,-766.5},{109.3,-783.1},{105.1,-786.2},{100.4,-788.4},{95.4,-789.6},{91.1,-789.9},{86.8,-789.5},{82.6,-788.4},{78.7,-786.7},{41,-764.6}},
    {{417,-608.3},{407.9,-602.6},{396.5,-596.6},{384.7,-591.6},{360.8,-582.7},{352.9,-579.5},{347.8,-577},{341.8,-572.9},{336.5,-568.2},{331.7,-562.8},{327.3,-556.4},{323.8,-549.4},{321.3,-542},{319.8,-534.3},{319.3,-526.5},{319.8,-518.9},{324.3,-483.3},{325.4,-476},{326,-467.1},{325.4,-456.4},{323.5,-447},{321.2,-440.4},{318.2,-434.1},{314.5,-428.2},{308.7,-420.7},{302.3,-413.8},{295.3,-407.4},{287.8,-401.6},{144.4,-300.1},{141.3,-297.3},{138.8,-293.8},{137,-290},{136.2,-285.8},{136.2,-281.5},{137.1,-277.4},{138.8,-273.6},{141.3,-270.2},{144.4,-267.4},{148.1,-265.4},{152,-264.1},{158.9,-262.3},{165.8,-261.1},{172.9,-260.5},{181,-260.4},{189.1,-261.1},{339.5,-279.1},{458.8,-293.1},{466.4,-293.6},{474.1,-293.4},{481.6,-292.4},{489.1,-290.7},{495.4,-288.5},{501.6,-285.8},{507.4,-282.5},{513,-278.8},{522.4,-270.1},{531.1,-260.7},{536.6,-253.9},{541.8,-246.8},{546.5,-239.4},{558.4,-222.8},{559.5,-220.7},{560,-218.4},{559.9,-216.1},{559.1,-213.9},{557.5,-211.7},{555.2,-210.1},{552.6,-209.3},{494.3,-203.6},{444.7,-199.1},{414.4,-197.3},{384,-196.2},{346.9,-196},{199.9,-196.9},{-97,-196.7},{-123.4,-196.8},{-129.5,-197},{-135.6,-197.4},{-141.6,-198.8},{-147.3,-201},{-152,-203.7},{-156.3,-207},{-160.1,-210.8},{-163.4,-215.1},{-166.4,-221.6},{-168,-229.6},{-169.1,-237.7},{-169.7,-245.8},{-169.7,-253.8},{-169.4,-259.2},{-168.3,-269.7},{-166.3,-279.7},{-163.5,-289.6},{-159.9,-299.3},{-155.2,-309.5},{-149.6,-319.3},{-143.1,-328.5},{-136,-337.2},{-128,-345.5},{-119.5,-353.2},{-110.4,-360.3},{-102.1,-366.1},{-93.3,-371.3},{-84.3,-376},{-75,-380.1},{-62.8,-384.7},{-50.2,-388.4},{-8.7,-401.7},{0.6,-405.9},{9.4,-410.8},{17.8,-416.5},{25.7,-422.9},{32.5,-429.3},{38.8,-436.3},{44.6,-443.7},{49.7,-451.6},{54.2,-459.9},{58.1,-468.3},{61.4,-477.1},{64,-486.1},{66,-495.2},{67.3,-504.9},{67.9,-514.7},{67.7,-524.4},{66.8,-534.2},{64.6,-545.4},{61.5,-556.4},{58.4,-565.3},{54.7,-573.9},{47.6,-588.7},{21,-649.7},{17.6,-657.9},{13.6,-665.8},{8.8,-673.3},{3.4,-680.4},{-2.6,-686.9},{-8.6,-692.4},{-15,-697.4},{-21.7,-701.9},{-33.5,-708.3},{-38.4,-710},{-43.6,-711},{-48.9,-711.1},{-54.1,-710.4},{-59.1,-709}},
    {{553.4,-751.8},{542.6,-735},{533.3,-722.1},{523.1,-709.5},{501.5,-686.1},{486,-669.9},{470,-654.2},{452.1,-637.6},{425.6,-614.7},{417,-608.3}},
    {{41,-764.6},{-59.1,-709}},
    {{-635.4,-168.5},{-421.9,-168.3}},
    {{-417.2,-175.8},{-634.8,-176.5}},
    {{-387.1,-175.7},{-417.2,-175.8}},
    {{-421.9,-168.3},{-393.1,-168.3}},
    {{-393.1,-168.3},{-198.2,-167.9}},
    {{-198.2,-167.9},{-254,-149},{-262.5,-145.6},{-270.8,-141.9},{-278.9,-138.6},{-285.6,-135},{-292,-130.9},{-297.9,-126.2},{-303.7,-120.7},{-308.9,-114.6},{-313.5,-108.1},{-317.5,-101.2},{-319,-94.5},{-319.7,-87.7},{-319.6,-80.9},{-318.5,-74.1},{-316.7,-67.5},{-313.9,-61.1},{-310.2,-55},{-305.9,-49.6},{-300.8,-44.7},{-295.2,-40.6},{-288.6,-36.2},{-281.7,-32.4},{-267.2,-25.7},{-231.9,-11.8},{-225.5,-8.5},{-211.2,-0.6}}};
const Poly WALLS[] = {   // T1 outer, T2 outer, T2 inner, link bend, T1 inner, T1 side; OpenStreetMap
    {{726.5,-79.9},{757.7,-65.5},{774.9,-56.1},{787.8,-48},{807.2,-34},{809.2,-38.4},{812.1,-36.4},{814.9,-32.1},{818.6,-26},{820.7,-21.7},{823.6,-15.1},{825.5,-9.5},{827,-2.4},{827.7,3.9},{827.6,11.1},{827,16.4}},
    {{689.3,-401.3},{698.3,-373.4},{732.6,-273.6},{728.1,-272.8},{730.4,-251.5},{731.1,-237.2},{731.2,-219.6},{730.2,-202.5},{727.8,-182.1},{722.7,-184.1},{719.7,-169.8},{718.2,-161.7},{717.2,-153.7},{716.8,-140.4},{717.4,-128.9},{718.3,-120},{719.6,-113},{721.3,-106.8},{723.5,-100.8},{726.2,-95},{729.3,-89.4},{733,-84.2},{731.7,-83.3}},
    {{672.8,-194.3},{666.2,-186.7},{660.1,-178.6},{654.6,-170.1},{649.7,-161.3},{645.2,-151.5},{641.5,-141.4},{638.6,-131.1},{636.4,-120.6},{635.4,-114},{634.8,-107.3},{634.7,-100.6},{635,-93.5},{636,-86.4},{637.4,-79.4}},
    {{652.4,-243.9},{655.1,-238},{658.8,-238},{662.4,-237.3},{665.7,-235.9},{668.3,-234.1},{670.5,-231.9},{672.3,-229.3},{673.6,-226.3},{674.6,-223},{675.1,-219.7},{675,-215.7},{674.3,-211.8},{672.9,-208},{669.3,-198.1}},
    {{643.4,-79.7},{641.9,-77.6},{628.4,-48.1},{625.9,-43.1},{623,-38.2},{619.8,-33.8},{616.3,-29.9},{614,-28.3},{611.5,-26.9},{608.4,-25.5},{605.1,-24.3},{605.5,-19.7},{590.3,-17},{579.8,-14.5},{561.2,-13.9}},
    {{713.7,17.9},{818.6,13.6}}};

constexpr float Z_GRASS = -.004f, Z_LINK = -.0068f, Z_RUN = -.008f, Z_BASE = -.012f;
constexpr float EDGE = .12f;      // asphalt runs this far past the outside of the white line

float hash(int x, int y) {
    uint32_t h = uint32_t(x) * 374761393u + uint32_t(y) * 668265263u; h = (h ^ (h >> 13)) * 1274126177u;
    return float((h ^ (h >> 16)) & 0xffffff) / 16777216.f;
}
float noise(float x, float y) {   // 0..1
    float fx = std::floor(x), fy = std::floor(y), u = x - fx, v = y - fy; int i = int(fx), j = int(fy);
    u = u * u * (3 - 2 * u); v = v * v * (3 - 2 * v);
    float a = hash(i, j) + (hash(i + 1, j) - hash(i, j)) * u, b = hash(i, j + 1) + (hash(i + 1, j + 1) - hash(i, j + 1)) * u;
    return a + (b - a) * v;
}
float cloud(float x, float y, float size, float least = 5) {   // about -1..1; detail finer than `least` is left out, so tones never change from cell to cell at random
    float r = 0, a = .55f; for (int k = 0; k < 5 && size > least; k++) { r += a * (2 * noise(x / size + 17.3f * k, y / size - 9.1f * k) - 1); a *= .5f; size *= .47f; } return r;
}

// One surface colour split into close tones, so that steps between neighbours stay under 1 %.
struct Tones {
    static constexpr int N = 56;
    int id[N]; float lo, hi;
    Tones(Scene& S, V tint, float lo_, float hi_, float roughDark, float roughPale, int finish, int tex, float metal = 0) : lo(lo_), hi(hi_) {
        for (int i = 0; i < N; i++) { float t = i / float(N - 1); id[i] = S.mat(tint * (lo + (hi - lo) * t), roughDark + (roughPale - roughDark) * t, metal, finish, 0, {}, tex); }
    }
    int at(float v) const { return id[std::clamp(int((v - lo) / (hi - lo) * (N - 1) + .5f), 0, N - 1)]; }
};

struct Sheet {
    Scene& S; float dz, tile, cellX, cellY;
    Vert vert(float x, float y) const { return {{x, y, ground(x, y) + dz}, groundNormal(x, y), {x / tile, y / tile}}; }
    template <class F> void convex(const P* q, int n, const F& tone) const {
        float cx = 0, cy = 0; for (int i = 0; i < n; i++) { cx += q[i].x / n; cy += q[i].y / n; }
        int m = tone(cx, cy);
        for (int i = 1; i + 1 < n; i++) {
            float A = (q[i].x - q[0].x) * (q[i + 1].y - q[0].y) - (q[i].y - q[0].y) * (q[i + 1].x - q[0].x);
            if (A > 3e-5f) S.smooth(vert(q[0].x, q[0].y), vert(q[i].x, q[i].y), vert(q[i + 1].x, q[i + 1].y), m);
        }
    }
    static int cut(const P* in, int n, P* out, float x, float side) {   // keep side * (p.x - x) >= 0
        int k = 0;
        for (int i = 0; i < n; i++) {
            P a = in[i], b = in[(i + 1) % n]; float da = side * (a.x - x), db = side * (b.x - x);
            if (da >= 0) out[k++] = a;
            if ((da > 0 && db < 0) || (da < 0 && db > 0)) out[k++] = {x, a.y + (b.y - a.y) * (da / (da - db))};
        }
        return k;
    }
    // Even-odd fill of any set of rings. Cut along every vertex height, so ground(y) is followed exactly at each cut.
    template <class F> void fill(const std::vector<Poly>& rings, const F& tone) const {
        struct E { float x0, y0, x1, y1; float at(float y) const { return y == y0 ? x0 : y == y1 ? x1 : x0 + (x1 - x0) * (y - y0) / (y1 - y0); } };
        std::vector<E> e; std::vector<float> ys; float lo = 1e9f, hi = -1e9f;
        for (const Poly& r : rings) for (size_t i = 0; i < r.size(); i++) {
            P a = r[i], b = r[(i + 1) % r.size()]; lo = std::min(lo, a.y); hi = std::max(hi, a.y); ys.push_back(a.y);
            if (a.y != b.y) { if (a.y > b.y) std::swap(a, b); e.push_back({a.x, a.y, b.x, b.y}); }
        }
        for (int k = int(std::floor(lo / cellY)) + 1; k * cellY < hi; k++) ys.push_back(k * cellY);
        std::sort(ys.begin(), ys.end()); ys.erase(std::unique(ys.begin(), ys.end(), [](float a, float b) { return b - a < 2e-4f; }), ys.end());
        std::sort(e.begin(), e.end(), [](const E& a, const E& b) { return a.y0 < b.y0; });
        std::vector<const E*> on; size_t next = 0;
        for (size_t k = 0; k + 1 < ys.size(); k++) {
            float y0 = ys[k], y1 = ys[k + 1], m = .5f * (y0 + y1);
            while (next < e.size() && e[next].y0 < m) on.push_back(&e[next++]);
            on.erase(std::remove_if(on.begin(), on.end(), [&](const E* q) { return q->y1 <= m; }), on.end());
            std::sort(on.begin(), on.end(), [&](const E* a, const E* b) { return a->at(m) < b->at(m); });
            for (size_t i = 0; i + 1 < on.size(); i += 2) {
                P t[4] = {{on[i]->at(y0), y0}, {on[i + 1]->at(y0), y0}, {on[i + 1]->at(y1), y1}, {on[i]->at(y1), y1}};
                float a = std::min(t[0].x, t[3].x), b = std::max(t[1].x, t[2].x);
                for (int c = int(std::floor(a / cellX)); c * cellX < b; c++) {
                    P u[10], v[10]; int n = cut(t, 4, u, c * cellX, 1); n = cut(u, n, v, (c + 1) * cellX, -1);
                    if (n > 2) convex(v, n, tone);
                }
            }
        }
    }
};

P beside(double s, float off) {   // off metres outside the white line: + beyond the left one, - beyond the right one
    Road r = road(s); V q = off >= 0 ? r.p + r.left * (r.wl + off) : r.p - r.left * (r.wr - off); return {q.x, q.y};
}
template <class A, class B> Poly belt(double s0, double s1, double ds, const A& inner, const B& outer) {   // ring between two offsets
    Poly p; int n = std::max(1, int(std::ceil((s1 - s0) / ds)));
    for (int i = 0; i <= n; i++) { double s = s0 + (s1 - s0) * i / n; p.push_back(beside(s, inner(s))); }
    for (int i = n; i >= 0; i--) { double s = s0 + (s1 - s0) * i / n; p.push_back(beside(s, outer(s))); }
    return p;
}
float rise(double s, double a, double b) { float t = std::clamp(float((s - a) / (b - a)), 0.f, 1.f); return t * t * (3 - 2 * t); }
float hump(double s, double a, double b, double c, double d) { return rise(s, a, b) * (1 - rise(s, c, d)); }

// Outside of the last corner, metres beyond the left white line. The cream paint starts under the kerb. Its outer edge is traced on
// clip frames 306 and 333 from s = -231 to -342, which agree within 0.2 m; from there to s = -410 it is read by eye from a November
// 2017 photo, +-2 m, and round the corner itself it is authored.
constexpr float CREAM_IN = 1.1f;
constexpr double CREAM_S0 = -546, CREAM_S1 = -231;
float creamEdge(double s) {
    constexpr float E[][2] = {{-546, 1.1f}, {-534, 6}, {-515, 21}, {-497, 30}, {-480, 32}, {-460, 30}, {-435, 26}, {-410, 23.5f}, {-375, 18.5f}, {-362, 14.5f}, {-350, 10.6f},
                              {-342, 8.3f}, {-334, 7.35f}, {-327, 6.4f}, {-321, 5.5f}, {-297, 4.8f}, {-256, 3.87f}, {-231, 3.5f}};
    const float x = float(s); size_t i = 1; while (i + 1 < std::size(E) && x > E[i][0]) i++;
    return E[i - 1][1] + (E[i][1] - E[i - 1][1]) * std::clamp((x - E[i - 1][0]) / (E[i][0] - E[i - 1][0]), 0.f, 1.f);
}

// Convex pieces covering a line at a constant half width, with a round joint at each corner.
template <class F> void strip(const Sheet& sh, const Poly& c, float half, const F& tone) {
    for (size_t i = 0; i + 1 < c.size(); i++) {
        float dx = c[i + 1].x - c[i].x, dy = c[i + 1].y - c[i].y, l = std::hypot(dx, dy); if (l < 1e-3f) continue;
        float nx = -dy / l * half, ny = dx / l * half;
        sh.fill({{{c[i].x + nx, c[i].y + ny}, {c[i].x - nx, c[i].y - ny}, {c[i + 1].x - nx, c[i + 1].y - ny}, {c[i + 1].x + nx, c[i + 1].y + ny}}}, tone);
        if (!i) continue;
        Poly o; for (int k = 0; k < 40; k++) o.push_back({c[i].x + half * std::cos(TAU * k / 40), c[i].y + half * std::sin(TAU * k / 40)});
        sh.fill({o}, tone);
    }
}
}   // namespace

// Soft patches, longer along the road than across it. Strength set from the clip at 0.4, 3.3 and 4.8 s with its light gradient
// and grid lanes removed: about 1 % for patches 0.6 to 1.2 m wide and 1.3 to 1.5 % for 1.2 to 6 m. The shader draws everything
// finer than that. Their positions are authored.
float roadTone(double s, float d) {
    const Road r = road(s); const V m = r.p + r.left * d; const float q = float(s);
    // Three paver widths laid side by side, each load a slightly different batch.
    int batch = std::clamp(int((d + r.wr) / (r.wl + r.wr) * 3), 0, 2), load = int(std::floor((q + 37 * batch) / 210));
    return 1 + .012f * cloud(m.x, m.y, 46) + .030f * cloud(m.x + 300, m.y, 7, 2) + .016f * (2 * hash(load + 50, batch) - 1)
        + .072f * (2 * noise(q / 8 + 40, d / 1.9f + 7) - 1) + .052f * (2 * noise(q / 4 + 90, d / 1.25f + 31) - 1)
        + .036f * (2 * noise(q / 1.7f + 60, d / .75f + 13) - 1)
        + .020f * (2 * noise(q / 55 + 9, d / 1.4f + 3) - 1);   // long wear streaks
}

void track(Scene& S) {
    const int asphalt = S.texture("assets/road.ppm"), turf = S.texture("assets/verge_grass.ppm");
    const Tones lane(S, ASPHALT_TINT, .84f, 1.16f, .84f, .90f, ASPHALT, asphalt);
    // Colours below are ratios to the track, read in linear light from the clip where both are side by side.
    const Tones apron(S, V{.60f, .605f, .59f}, .82f, 1.18f, .86f, .92f, ASPHALT, asphalt);   // run-off is darker than the track
    const Tones service(S, V{.56f, .555f, .49f}, .82f, 1.18f, .86f, .92f, ASPHALT, asphalt);   // road behind the left rail, darker and browner still
    const Tones sand(S, V{2.67f, 2.35f, 1.82f}, .80f, 1.20f, .94f, .97f, CONCRETE, asphalt);
    // Turf is a dark layer of blades that shade each other. The TURF finish handles the shading between blades and keeps the
    // base reflection at 0.4 %; a plain dielectric's 4 % would render these colours pale.
    // Tints aim at the clip's grass to asphalt ratio in scene light: the straight at 3.3 s, Turns 2 and 3 at 17.6 s.
    const Tones verge(S, V{.87f, .86f, .16f}, .74f, 1.26f, 1, 1, TURF, turf, 0), infield(S, V{1.10f, 1.08f, .32f}, .74f, 1.26f, 1, 1, TURF, turf, 0);
    // Second green and the strip outside the straight before Turn 1: flat grey-green with tyre marks across them in the clip, so a
    // worn mat and not lawn. Same finish and tint as the green edge strip in bh_surface.cpp. No tall blades here.
    const int mat = S.mat(RUNOFF_TINT, .84f, 0, RUNOFF, 0, {}, turf);

    auto laneTone = [&](float x, float y) { return lane.at(1 + .055f * cloud(x, y, 46) + .030f * cloud(x + 300, y, 9)); };
    auto linkTone = [&](float x, float y) { return y < 9 ? laneTone(x, y) : service.at(1 + .07f * cloud(x, y + 40, 38) + .035f * cloud(x, y, 12)); };
    auto apronTone = [&](float x, float y) { return apron.at(1 + .085f * cloud(x, y + 90, 38) + .040f * cloud(x, y, 12)); };
    auto sandTone = [&](float x, float y) { return sand.at(1 + .10f * cloud(x, y, 70, 11) + .06f * cloud(x, y, 17, 11)); };
    auto grassTone = [&](float x, float y) { return (y > 0 ? verge : infield).at(1 + .11f * cloud(x, y, 24, 4.5f) + .08f * cloud(x, y, 6, 4.5f)); };

    // ---- road: rows at s = k * STEP, sixty columns. A few metres run on at each end to meet the rest of the lap.
    {
        const int k0 = int((S0 - 4) / STEP), k1 = int((S1 + 4) / STEP), C = 60;
        std::vector<Vert> prev(C + 1), row(C + 1);
        for (int k = k0; k <= k1; k++) {
            const double s = k * STEP; const Road r = road(s);
            for (int c = 0; c <= C; c++) {
                float o = -(r.wr + EDGE) + (r.wl + r.wr + 2 * EDGE) * c / C; V q = r.p + r.left * o; q.z = ground(q.x, q.y);
                row[c] = {q, groundNormal(q.x, q.y), roadUV(q.x, q.y)};
            }
            if (k > k0) for (int c = 0; c < C; c++) {
                float d = -(r.wr + EDGE) + (r.wl + r.wr + 2 * EDGE) * (c + .5f) / C;
                int mat = lane.at(roadTone(s - STEP / 2, d));
                S.smooth(prev[c + 1], prev[c], row[c], mat); S.smooth(prev[c + 1], row[c], row[c + 1], mat);
            }
            prev.swap(row);
        }
    }

    // ---- bare ground under everything
    // Finer cells where ground() curves, so this sheet stays below the others.
    {
        struct Part { float x0, x1, y0, y1, cx, cy; };
        for (const Part& q : {Part{GROUND_X0, -200, GROUND_Y0, 7, 4, 2}, {GROUND_X0, -240, 7, 18, 4, 2}, {GROUND_X0, -200, 18, GROUND_Y1, 4, 2}, {-200, 455, GROUND_Y0, 7, 5, 4}, {-200, 455, 18, GROUND_Y1, 5, 4}, {-240, 600, 7, 18, 1, .5f},
                              {-200, 455, -14, 7, 5, 4}, {455, GROUND_X1, GROUND_Y0, 7, 4, 2}, {600, GROUND_X1, 7, 18, 4, 2}, {455, GROUND_X1, 18, GROUND_Y1, 4, 2}})
            Sheet{S, Z_BASE, 8, q.cx, q.cy}.fill({{{q.x0, q.y0}, {q.x1, q.y0}, {q.x1, q.y1}, {q.x0, q.y1}}}, sandTone);
    }

    // ---- run-off and link asphalt
    const Sheet run{S, Z_RUN, 8, 2.5f, 1}, link{S, Z_LINK, 8, 2.5f, 1};
    auto none = [](double) { return -.05f; };
    // Both sides of the straight: pit entry to pit exit on the right, service strip behind the rail on the left.
    // The strip over the VERGE waves is cut finer, as the bare ground below it is.
    Sheet{S, Z_LINK, 8, 1, .5f}.fill({{{-231, 7}, {-231, 18}, {560, 18}, {560, 7}}}, linkTone);
    link.fill({{{-240.5f, 18}, {-240, 18.2f}, {560, 18.2f}, {560, 18}}, {{-262, -17.4f}, {-262, 7}, {560, 7}, {560, -6}, {598, -6}, {598, -14}, {560, -16}, {520, -20}, {428, -27.5f}, {-19, -27.5f}, {-47, -27.3f}, {-76, -22.6f}, {-98, -20.1f}, {-114, -18.2f}, {-200, -17.8f}}}, linkTone);
    run.fill({{{-150, -20}, {-150, -157}, {520, -157}, {520, -20}}}, apronTone);   // paddock
    
    // Turns 1 to 3, outside, to the mapped walls. The first 30 m still lie under the VERGE waves.
    Sheet{S, Z_RUN, 8, 1, .5f}.fill({{{560, 0}, {590, 0}, {590, 18.4f}, {560, 18.2f}}}, apronTone);
    {
        Poly p{{590, 0}, {590, 18.4f}, {713.7f, 19.2f}, {828.3f, 17.2f}};
        const Poly &o1 = WALLS[0], &o2 = WALLS[1];
        for (size_t i = o1.size(); i-- > 0;) p.push_back(o1[i]);
        for (size_t i = o2.size(); i-- > 0;) if (o2[i].y < -84 && o2[i].y > -145) p.push_back(o2[i]);
        p.push_back(beside(893, 0));
        for (double s = 890; s > 700; s -= 4) { Road r = road(s); p.push_back({r.p.x, r.p.y}); }
        run.fill({p}, apronTone);
    }
    // Inside of Turns 1 to 3: everything between the road, the infield and the mapped walls. Greens go on top.
    {
        Poly p{{560, -5}, {560, -14}, {500, -15.4f}, {500, -28}, {541, -33}, {500, -40}, {500, -108}, {512, -112}, {560, -119}, {604, -152}, {612, -178}, {646, -190}, {664, -186}};
        const Poly& bend = WALLS[3];
        for (size_t i = bend.size(); i-- > 0;) p.push_back(bend[i]);
        p.push_back({672, -262}); p.push_back(beside(1006, -.02f));
        for (double s = 1002; s > 570; s -= 4) { Road r = road(s); p.push_back({r.p.x, r.p.y}); }
        run.fill({p}, apronTone);
    }
    for (Poly w : WALLS) {
        if (w[0].y < -400) w.erase(w.begin(), w.begin() + 2);   // Turn 2 outer line: its first run stands on sand
        strip(run, w, 1.3f, apronTone);
    }
    // Service road along the outside of Turn 3, with sand between it and the white line. Read from the clip at 18.8 s.
    run.fill({belt(886, 985, 2, [](double s) { return .02f + 3.2f * hump(s, 896, 912, 945, 985); }, [](double s) { return .4f + 8.1f * hump(s, 880, 890, 950, 985); })}, apronTone);
    // Turn 4 and the last corner. Authored, except the cream paint outside the last corner: see creamEdge().
    run.fill({belt(1405, 1700, 3, none, [](double s) { return 26 * hump(s, 1405, 1500, 1560, 1700) + .6f; })}, apronTone);
    run.fill({belt(1440, 1600, 3, [](double) { return -.05f; }, [](double s) { return -(.6f + 5.5f * hump(s, 1440, 1490, 1520, 1600)); })}, apronTone);
    {
        auto lane = [](double s) {   // grey asphalt outside the cream, wider round the corner; it meets the service strip at s = -231
            const float old = .6f + 9.f * hump(s, -590, -500, -430, -330) + 4.2f * rise(s, -330, -262);
            return std::max({old, creamEdge(s) + 3 + 5 * hump(s, -546, -500, -400, -320), s > -262 ? 1.55f + 8.95f * std::min(1.f, float(s + 262) / 22) : 0.f});
        };
        auto in = [](double) { return CREAM_IN; };
        run.fill({belt(-590, CREAM_S0, 3, none, lane)}, apronTone);
        run.fill({belt(CREAM_S0, CREAM_S1, 2, none, in)}, apronTone);
        run.fill({belt(CREAM_S0, CREAM_S1, 2, creamEdge, lane)}, apronTone);
        const Tones cream(S, V{1.72f, 1.48f, 1.f}, .84f, 1.16f, .80f, .88f, ASPHALT, asphalt);   // read from the clip at 6.1 s against the road beside it
        run.fill({belt(CREAM_S0, CREAM_S1, 2, in, creamEdge)}, [&](float x, float y) { return cream.at(1 + .075f * cloud(x + 60, y, 26) + .055f * cloud(x, y - 40, 7)); });
    }
    run.fill({belt(-560, -255, 3, [](double) { return -.05f; }, [](double s) { return -(.6f + 4.5f * hump(s, -540, -490, -470, -420) + 6.f * rise(s, -330, -262)); })}, apronTone);
    for (const Poly& l : LOOPS) strip(run, l, l.size() == 2 || (l[0].y > -178.f && l[0].y < -160.f) ? 5.f : 6.2f, apronTone);

    // ---- grass
    const Sheet green{S, Z_GRASS, 3, 2, 1};
    auto flat = [&](const std::vector<Poly>& r) { green.fill(r, grassTone); };
    const Sheet mats{S, Z_GRASS, ROAD_TILE, 3, 1};
    auto worn = [&](const std::vector<Poly>& r) { mats.fill(r, [&](float, float) { return mat; }); };
    for (const Poly& g : GREEN) flat({g});
    // Left verge of the straight, from the white line to the rail, broken by the service gap at s 585 to 592.
    // At bay_artist's breaks in the rail each new length starts farther out and curves back in; the grass follows its foot.
    auto railFoot = [](double s) {
        constexpr float BREAK[][4] = {{239.1f, 7, 1.9f, 80}, {512, 11, .3f, 4}, {585, 7, .3f, 4}};   // end, gap, set back, hook
        // Along bay_artist's rail: its offset from the normal line after the first break. Upstream of its start at s = -165 the
        // edge runs straight on, as the clip shows at 6.1 s.
        constexpr float FIRST[][2] = {{0, 0}, {1, 4.73f}, {6.7f, 3.13f}, {12.2f, 1.83f}, {16.3f, 1.08f}, {20, .83f}, {30, .70f}, {50, .61f}, {60, .48f}, {70, .38f}, {80, .29f},
                                      {90, .17f}, {100, .08f}, {115, .04f}, {130, -.03f}, {180, -.04f}, {205, -.15f}, {225, -.35f}, {239.1f, -.50f}};
        constexpr float START[][2] = {{-165, 5.95f}, {-150, 5.7f}, {-120, 5.45f}, {-94, 5.25f}, {-68, 5.05f}, {-30, 4.9f}, {0, 4.72f}};
        const float x = float(s);
        float o = x < -165 ? 5.95f : 4.72f;
        for (size_t i = 1; i < std::size(START); i++) if (x >= START[i - 1][0] && x < START[i][0])
            o = START[i - 1][1] + (START[i][1] - START[i - 1][1]) * (x - START[i - 1][0]) / (START[i][0] - START[i - 1][0]);
        for (size_t i = 1; i < std::size(FIRST); i++) if (x > FIRST[i - 1][0] && x <= FIRST[i][0])
            o += FIRST[i - 1][1] + (FIRST[i][1] - FIRST[i - 1][1]) * (x - FIRST[i - 1][0]) / (FIRST[i][0] - FIRST[i - 1][0]);
        for (auto& b : BREAK) {
            const float a = x - b[0], t = std::clamp(1 - (a - b[1]) / b[3], 0.f, 1.f), from = &b == BREAK ? -.50f : 0;
            if (a > 0) o += a < b[1] ? from + (b[2] - from) * a / b[1] : b[2] * t * t * (3 - 2 * t);
        }
        return o;
    };
    Sheet{S, Z_GRASS, ROAD_TILE, 1, .5f}.fill({belt(-231, 585, 1, [](double) { return .02f; }, railFoot)}, grassTone);
    // Pit entry: grass from the lane's outer white line to a metre behind the rail foot, ending square at x = -42.
    {
        Poly p;
        for (auto& q : PIT_ENTRY_EDGE) p.push_back({q[0], q[1] - .06f});
        // Its back edge runs on to the mapped grass between x = -200 and -93, so no bare ground shows behind the rail.
        for (P q : Poly{{-42, -26.9f}, {-45, -26.8f}, {-75.5f, -22.1f}, {-93.2f, -21.6f}, {-105.5f, -19.6f}, {-117.9f, -18.1f}, {-130, -17.6f}, {-154, -17.6f}, {-201, -18}}) p.push_back(q);
        flat({p});
    }
    // Green mat outside the straight before Turn 1 and on round the corner behind the kerb, in one piece. The clip at 12.2 s shows its
    // outer edge at y = 15.0 at x = 670; round the corner it ends 2.4 m outside the white line. Between the two (x 706 to 723) it is authored.
    {
        Poly p; for (double s = 592; s <= 752; s += 1) p.push_back(beside(s, .02f));
        for (double s = 752; s >= 717; s -= 1) p.push_back(beside(s, 2.4f + .7f * rise(s, 746, 752)));
        for (P q : Poly{{721.8f, 9.2f}, {719.5f, 11.3f}, {716, 13.8f}, {712, 15.4f}, {706, 16.15f}, {670, 15}, {592, 12.42f}}) p.push_back(q);
        worn({p});
    }
    // Greens inside Turn 1, traced on clip frames 492 to 718 laid on ground() with reference_renderer's camera, good to about +-1 m.
    // First: slanted start (598 at the white line; x 588 to 594 read by eye from the onboard frame 1320, the rest authored), then a long curve away from the white line at
    // x = 621 and down the near side of the service road. Below y = -80 it follows the mapped strip to the Turn 2 wall.
    {
        Poly p{{579.8f, -14.5f}, {583, -11}, {588, -9.5f}, {591.2f, -8.7f}, {594.4f, -8}};   // the hatching in bh_surface.cpp ends on this line
        for (double s = 598; s <= 620; s += 2) p.push_back(beside(s, -.03f));
        const V nose[] = {{611.2f, -8.0f}, {616.7f, -8.1f}, {622.6f, -9.5f}, {627.2f, -11.8f}, {631.3f, -15.3f}, {634.2f, -19.3f}, {636.2f, -24.5f}, {637.4f, -29.7f}, {638.3f, -35.6f}, {638.8f, -41.5f}, {639.4f, -49.0f},
                          {640.0f, -56.6f}, {640.9f, -64.1f}, {642.0f, -71.6f}, {643.3f, -79.0f}, {644.5f, -86.3f}, {645.0f, -91.4f}};
        for (size_t i = 1; i + 2 < std::size(nose); i++) for (int k = 0; k < 6; k++) {   // Catmull-Rom through the readings
            const float u = k / 6.f, v = u * u, w = v * u; const V &a = nose[i - 1], &b = nose[i], &c = nose[i + 1], &d = nose[i + 2];
            V q = (b * 2 + (c - a) * u + (a * 2 - b * 5 + c * 4 - d) * v + (b * 3 - a - c * 3 + d) * w) * .5f; p.push_back({q.x, q.y});
        }
        for (P q : Poly{{652.8f, -82}, {651, -86}, {643.4f, -79.7f}, {641.9f, -77.6f}, {628.4f, -48.1f}, {625.9f, -43.1f}, {623, -38.2f},
                        {619.8f, -33.8f}, {616.3f, -29.9f}, {614, -28.3f}, {611.5f, -26.9f}, {608.4f, -25.5f}, {605.1f, -24.3f}, {605.5f, -19.7f}, {590.3f, -17}}) p.push_back(q);
        flat({p});
    }
    // Second green, out to the inside of Turn 1, with the dark asphalt tongue left open.
    {
        Poly p{{646.8f, -7.85f}};
        for (double s = 648; road(s).p.y - road(s).wr > -69.f || s < 740; s += 2) p.push_back(beside(s, -.03f));
        for (P q : Poly{{659.6f, -72.9f}, {657.1f, -63.0f}, {654.8f, -51.1f}, {653.4f, -41.4f}, {652.1f, -31.7f}, {650.2f, -21.8f}, {647.2f, -13.7f}}) p.push_back(q);
        worn({p, {{694.9f, -30.4f}, {691.3f, -30.7f}, {687.2f, -32.4f}, {682.7f, -35.6f}, {676.4f, -41.2f}, {669.0f, -48.4f}, {660.2f, -57.8f}, {659.6f, -60.4f}, {660.8f, -63.7f}, {662.5f, -64.1f}, {666.5f, -61.3f},
                  {673.0f, -54.3f}, {679.7f, -47.1f}, {686.0f, -40.5f}, {690.8f, -35.6f}, {694.2f, -31.9f}}});
    }
    // Outside of Turns 2 and 3: grass up to the white line on both sides of the service road at s 840 to 845, ending in a
    // point at s = 908 with sand behind it. Read from the clip.
    flat({belt(823, 840, 1, [](double) { return .02f; }, [](double s) { return 2.6f + 3 * rise(s, 823, 828); })});
    {
        Poly p; for (double s = 845; s <= 902; s += 3) p.push_back(beside(s, .02f + 1.2f * rise(s, 886, 902)));
        p.push_back(beside(908, 5.4f)); p.push_back({713.1f, -161}); p.push_back({714.4f, -153.7f}); p.push_back({714.3f, -140.4f}); p.push_back({714.9f, -128.9f}); p.push_back({716.2f, -118}); p.push_back({718.4f, -108}); p.push_back({721.8f, -98.4f}); p.push_back({725, -91.6f});
        flat({p});
    }
}
}
