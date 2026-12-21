"""Recreate the SUMO inputs and scene from the campus screenshot traces."""
from pathlib import Path
from math import cos, dist, radians, sqrt
import json
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parent
M_PER_PIXEL = 6.5 / 13  # provisional road width proxy, replace when measured
# Digitising grid is screenshot rotated clockwise 45 degrees and enlarged 2x.
# Grid (400,200) corresponds to satellite (255,309), our ENU origin.
def enu(point):
    x,y = point
    k = M_PER_PIXEL / (2*sqrt(2))
    return [round(k*(x+y-600),3),round(k*(x-y-200),3)]

def pairs(values):
    return list(zip(values[::2],values[1::2],strict=True))

nodes = {}
roads = []
buildings = []
def node(name,x,y):
    nodes[name] = enu((x,y))

def rounded_shape(points):
    """Round interior bends with short quadratic curves anchored to each leg."""
    rounded = [points[0]]
    for before, corner, after in zip(points, points[1:], points[2:]):
        incoming = dist(before, corner)
        outgoing = dist(corner, after)
        if min(incoming, outgoing) < 0.5:
            rounded.append(corner)
            continue
        incoming_unit = [(b - a) / incoming for a, b in zip(before, corner)]
        outgoing_unit = [(b - a) / outgoing for a, b in zip(corner, after)]
        dot = sum(a * b for a, b in zip(incoming_unit, outgoing_unit))
        if dot > cos(radians(6)):
            rounded.append(corner)
            continue
        trim = min(3.0, incoming / 4, outgoing / 4)
        start = [x - trim * d for x, d in zip(corner, incoming_unit)]
        end = [x + trim * d for x, d in zip(corner, outgoing_unit)]
        for i in range(5):
            t = i / 4
            rounded.append([
                round((1 - t)**2 * a + 2 * t * (1 - t) * b + t**2 * c, 3)
                for a, b, c in zip(start, corner, end)
            ])
    return rounded + [points[-1]]

def road(name,a,b,*coords,uncertain=False,edge_ids=None):
    shape = rounded_shape([nodes[a],*map(enu,pairs(coords)),nodes[b]])
    forward, reverse = edge_ids or (name+'_f', name+'_r')
    for edge_id,start,end,line in [(forward,a,b,shape),(reverse,b,a,shape[::-1])]:
        roads.append(dict(id=edge_id,segment=name,**{'from':start,'to':end},
                          shape=line,numLanes=1,width=3.25,access_unverified=uncertain))

def roof(name,*coords):
    poly = list(map(enu,pairs(coords)))
    buildings.append(dict(id=name,polygon=poly+[poly[0]]))

# Convention centre and clipped northern approach
node('N_cut',849,-204)
node('CC_fork',400,-158)
node('CC_approach_join',438,-198)
node('CC_rear_join',114,-151)
node('CC_garden_join',98,218)
node('CC_W',88,34)
node('CC_E',400,32)
node('R_N',400,164)
node('R_W',364,200)
node('R_S',400,236)
node('R_E',436,200)
road('north_access','N_cut','CC_approach_join',452,-203)
road('north_access_CC','CC_approach_join','CC_fork',417,-174)
road('CC_rear','CC_fork','CC_rear_join')
road('CC_rear_W','CC_rear_join','CC_W',100,-148,93,-139,91,-125)
road('CC_side','CC_fork','CC_E')
road('CC_front','CC_W','CC_E',220,34,322,34,uncertain=True)
road('CC_garden','CC_W','CC_garden_join',80,191,84,207)
road('CC_garden_R','CC_garden_join','R_W',116,222,312,218,344,214)
road('CC_link','CC_E','R_N')
road('circle_NE','R_N','R_E',418,169,431,182)
road('circle_SE','R_E','R_S',431,218,418,231)
road('circle_SW','R_S','R_W',382,231,369,218)
road('circle_NW','R_W','R_N',369,182,382,169)

# Academic perimeter and approaches either side of the long planted island
node('N34',719,238)
node('N45',949,279)
node('E5',1265,480)
node('SE',1117,789)
node('outer_mid',1163,693)
node('S56',951,823)
node('S67',747,862)
node('S17',494,914)
node('arc_S',236,964)
node('arc_N',207,892)
node('B1_W',288,765)
node('plaza_S',407,516)
node('plaza_N',420,436)
node('B2_cut',204,427)
node('E_cut',1324,1406)
node('N3',484,201)
road('island_head','R_E','N3')
road('north_3','N3','N34',590,216)
road('north_4','N34','N45')
road('north_5','N45','E5',1277,331,1300,337,1310,348,1309,367,1289,423)
road('outer_5','E5','outer_mid',1204,614,uncertain=True)
road('outer_5s','outer_mid','SE',uncertain=True)
road('south_5','SE','S56')
road('south_6','S56','S67')
road('south_7','S67','S17')
road('south_1','S17','arc_S',369,937)
node('arc_W_cut',166,899)
node('arc_E_cut',197,1011)
road('arc_west','arc_N','arc_W_cut',187,890)
road('arc_east','arc_S','arc_E_cut',226,987,211,1003)
road('boundary_arc','arc_S','arc_N',235,945,229,925,219,906)
road('diagonal_1','arc_N','B1_W',234,866)
road('diagonal_field','B1_W','plaza_S',375,573,391,536)
road('plaza','plaza_S','plaza_N')
road('island_W','plaza_N','R_S',401,398,399,261)
road('island_E','N3','plaza_N',481,247,450,402,uncertain=True)
road('B2_approach','plaza_S','B2_cut',367,479,351,466,285,449)
road('east_access','SE','E_cut',1095,856,963,1191,957,1211,962,1226,977,1238,1147,1315)

# Both sides of the amphitheatre, transverse passages and B1 forecourt
node('A34',675,481)
node('A45',915,523)
node('A56',906,580)
node('A67',687,620)
node('A17',441,665)
node('B1_E',460,767)
node('B5_inner',929,704)
road('A_3','plaza_N','A34',510,451)
road('A_4','A34','A45',840,510)
road('A_end','A45','A56',917,541,915,561)
road('A_6','A56','A67',817,595)
road('A_7','A67','A17')
road('A_stage','A17','plaza_S',440,565,432,537)
road('B1_link','A17','B1_E')
road('B1_front','B1_W','B1_E',320,761,360,751,397,751,430,756,uncertain=True)
road('gap_17','B1_E','S17',481,819,487,887,uncertain=True)
road('gap_34','N34','A34',698,359,uncertain=True)
road('gap_45','N45','A45',924,396,952,446,946,483,uncertain=True)
road('gap_56a','A56','B5_inner',926,633,uncertain=True)
road('gap_56b','B5_inner','S56',uncertain=True)
road('gap_67','A67','S67',724,759,uncertain=True)
road('B5_cross','B5_inner','outer_mid',992,696,1079,694,uncertain=True)

# Approximate ground envelopes. Roof overhangs and enclosed courts simplified.
roof('B11',109,-136,378,-141,381,15,110,17)
roof('B03',501,222,697,254,660,459,463,423,478,340,511,341,516,322,485,315)
roof('B04',736,262,926,293,906,383,884,394,898,417,888,498,696,464,709,386,739,388,744,366,718,357)
roof('B05_N',966,302,1270,354,1252,444,949,392)
roof('B05_C',968,435,1082,440,1087,666,956,677)
roof('B05_E',1180,466,1243,494,1156,673,1095,659)
roof('B05_S',954,722,1122,713,1103,772,966,800)
roof('B06',708,637,886,603,926,808,765,838,741,751,766,743,762,722,730,728)
roof('B07',465,682,673,643,696,733,664,741,670,762,707,756,726,846,509,890,498,800,536,792,530,772,483,781)
roof('B01',324,801,359,778,407,776,440,791,461,828,462,873,436,899,397,908,353,895,320,861,315,830)

# Extension screenshot registration: original pixels -> extension pixels.
# Affine fit from matching image features in the overlap. Keep the existing
# ENU origin and scale. The extension tracing grid is rotated 45° at 2x.
EXTENSION_AFFINE = ((0.823131, 0.002255, 293.684),
                    (0.000642, 0.824912, 228.406))

def extension_grid(x, y):
    """Convert an extension tracing point to the original tracing grid."""
    k = 1 / (2 * sqrt(2))
    u = 397 + k * (x + y - 1300)
    v = 354 + k * (y - x - 300)
    (a, b, tx), (c, d, ty) = EXTENSION_AFFINE
    det = a * d - b * c
    old_u = (d * (u - tx) - b * (v - ty)) / det
    old_v = (a * (v - ty) - c * (u - tx)) / det
    return (400 + sqrt(2) * (old_u - old_v + 54),
            200 + sqrt(2) * (old_u + old_v - 564))

def extension_points(coords):
    return [value for x, y in pairs(coords) for value in extension_grid(x, y)]

for name, x, y in (
    ('ext_approach_end', 1021, 792),
    ('ext_garden_end', 109, 1159),
    ('ext_lower_w', 212, 649),
    ('ext_lower_e', 477, 648),
    ('ext_court_w', 212, 488),
    ('ext_court_e', 465, 487),
    ('ext_gap2_w', 213, 330),
    ('ext_gap2_join', 419.061, 326),
    ('ext_gap1_w', 213, 176),
    ('ext_gap1_join', 412.6969, 169.9633),
    ('ext_top_bend', 220, 18),
    ('ext_top_end', 577, 3),
    # NetEdit's J1 and J2, snapped to the crossing and top access.
    ('J1', 425.65, 487.55),
    ('J2', 406.10, 8.22),
):
    node(name, *extension_grid(x, y))

road('ext_approach', 'N_cut', 'ext_approach_end',
     *extension_points((922, 798, 1003, 793)))
road('ext_garden_spur', 'CC_garden_join', 'ext_garden_end',
     *extension_points((200, 1150, 176, 1156, 131, 1159)))
road('ext_west_lower', 'CC_rear_join', 'ext_lower_w',
     *extension_points((218, 832, 214, 790, 212, 711)), uncertain=True)
road('ext_west_middle', 'ext_lower_w', 'ext_court_w',
     *extension_points((211, 559)), uncertain=True)
road('ext_west_court', 'ext_court_w', 'ext_gap2_w')
road('ext_west_gap2', 'ext_gap2_w', 'ext_gap1_w')
road('ext_west_upper', 'ext_gap1_w', 'ext_top_bend',
     *extension_points((212, 40, 214, 25)))
road('ext_top_access', 'ext_top_bend', 'J2',
     *extension_points((238, 17, 390, 9)))
road('ext_top_access_end', 'J2', 'ext_top_end',
     *extension_points((514, 3)))
road('ext_gap1', 'ext_gap1_w', 'ext_gap1_join',
     *extension_points((238, 175, 303, 176, 374, 172, 393, 171)), uncertain=True)
road('ext_gap2', 'ext_gap2_w', 'ext_gap2_join',
     *extension_points((242, 327, 317, 326, 384, 326, 402, 326)), uncertain=True)
road('ext_court_crossing', 'ext_court_w', 'J1',
     *extension_points((252, 489, 393, 488)), uncertain=True)
road('ext_court_crossing_e', 'J1', 'ext_court_e', uncertain=True)
road('ext_field_side', 'J1', 'ext_gap2_join', edge_ids=('E0', '-E0'))
road('ext_field_side_middle', 'ext_gap2_join', 'ext_gap1_join')
road('ext_field_side_top', 'ext_gap1_join', 'J2')
road('ext_lower_crossing', 'ext_lower_w', 'ext_lower_e',
     *extension_points((248, 651, 331, 651, 403, 647)), uncertain=True)
road('ext_sports_lower', 'CC_approach_join', 'ext_lower_e',
     *extension_points((485, 797, 481, 777, 479, 707)), uncertain=True)
road('ext_sports_upper', 'ext_lower_e', 'ext_court_e',
     *extension_points((474, 570, 472, 500)), uncertain=True)

# Simplified building envelopes inside the added selection. Names are unset.
for building_id, coords in (
    ('EXT_B01', (224, 34, 402, 29, 405, 148, 224, 157)),
    ('EXT_B02', (224, 190, 406, 185, 412, 305, 224, 312)),
    ('EXT_B03', (224, 345, 411, 340, 418, 464, 224, 473)),
    ('EXT_B04', (224, 508, 461, 509, 469, 625, 424, 630, 364, 636, 224, 636)),
    ('EXT_B05', (224, 666, 466, 665, 475, 775, 447, 801, 225, 811)),
):
    roof(building_id, *extension_points(coords))
    buildings[-1]['name'] = None

def xml(tag,filename,items):
    root = ET.Element(tag)
    for name, attrs in items:
        ET.SubElement(root,name,{k:str(v) for k,v in attrs.items()})
    ET.indent(root)
    ET.ElementTree(root).write(ROOT/filename,encoding='utf-8',xml_declaration=True)

junction_radii = {'plaza_S': 5, 'J1': 3, 'J2': 3, 'ext_gap1_join': 2.5, 'ext_gap2_join': 2.5}
xml('nodes','nodes.nod.xml',[('node',dict(id=n,x=x,y=y,type='priority',
                                         radius=junction_radii.get(n, 0.5 if n.startswith('R_') else 1.5)))
                              for n,(x,y) in nodes.items()])
xml('types','types.typ.xml',[('type',dict(id='campus',numLanes=1,width=3.25,spreadType='right'))])
xml('edges','edges.edg.xml',[('edge',{'id':e['id'],'from':e['from'],'to':e['to'],
    'type':'campus','numLanes':1,'spreadType':'right',
    'shape':' '.join(f'{x},{y}' for x,y in e['shape'])}) for e in roads])
turns=[]
for e in roads:
    exits=[f for f in roads if e['to']==f['from']]
    for f in exits:
        if len(exits)==1 or f['segment']!=e['segment']:
            turns.append(('connection',{'from':e['id'],'to':f['id'],'fromLane':0,'toLane':0}))
xml('connections','connections.con.xml',turns)
xml('additional', 'extension_buildings.add.xml', [
    ('poly', dict(id=b['id'], type='building_placeholder', color='102,145,177',
                  fill='true', layer='-1',
                  shape=' '.join(f'{x},{y}' for x,y in b['polygon'])))
    for b in buildings if b['id'].startswith('EXT_')
])
scene=dict(frame='Local ENU, metres [east,north], flat U=0, satellite up assumed north',
           origin_satellite_px=[255,309],sumo_net_offset=[0,0],
           scale_anchor=dict(status='assumed',measured_distance_m=None,
                             proxy='13 satellite pixels across north approach assumed 2 x 3.25 m',
                             metres_per_pixel=M_PER_PIXEL),
           extension_reference=dict(image='../refs/gmaps_extension.png',
                                    original_to_extension_pixel_affine=EXTENSION_AFFINE),
           nodes=nodes,edges=roads,buildings=buildings,excluded_edges=[],
           candidate_kiosks=[],bays=[],depot=None,crowd_hotspots=[])
(ROOT/'campus_trace_spec.json').write_text(json.dumps(scene,indent=2)+'\n')
