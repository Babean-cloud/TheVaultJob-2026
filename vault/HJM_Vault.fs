FeatureScript 3112;
import(path : "onshape/std/common.fs", version : "3112.0");

// The Vault Job · HJM vault（12-03 v2，参照 Shapr3D 导出的 STEP 重做）
// 外形 52 x 54 x 48，所有壁厚 2.4。从下往上：实心厚底（圆角过渡）→ 肚子 → 45° 收肩 → 细颈（开口 33 x 35）→ 45° 外扩的漏斗口。
// 漏斗：上口内宽约 45 x 47，球落在斜面上会自己滚进颈口；收肩让翻倒时球不容易掉出来。所有斜面都是 45°，不用支撑。
// 拉钩贴地：底面和盒子底面齐平，拉绳孔中心离地 5 mm，拉的时候不容易翻。
// 正面和两侧各有 5 条竖向镂空槽（宽 3.6，比球小得多），省料；HJM 镂空在背面。
// 打印：底面朝下直接打，不加支撑。
// 局部坐标：原点 = 底面中心；-Y 是正面（拉钩那一面）；+Z 向上。

const MM = millimeter;
const SIZE_W = { (millimeter) : [40, 52, 120] } as LengthBoundSpec;
const SIZE_D = { (millimeter) : [40, 54, 120] } as LengthBoundSpec;
const SIZE_H = { (millimeter) : [35, 48, 120] } as LengthBoundSpec;
const SHOULDER = { (millimeter) : [3, 7, 9] } as LengthBoundSpec;
const C_BODY = color(0.200, 0.400, 0.780);   // blue PLA, like the vault in the briefing

annotation { "Feature Type Name" : "HJM Vault" }
export const hjmVault = defineFeature(function(context is Context, id is Id, definition is map)
    precondition
    {
        annotation { "Name" : "Width (X)" }
        isLength(definition.width, SIZE_W);
        annotation { "Name" : "Depth (Y)" }
        isLength(definition.depth, SIZE_D);
        annotation { "Name" : "Height" }
        isLength(definition.height, SIZE_H);
        annotation { "Name" : "Shoulder / funnel step (bigger = smaller mouth)" }
        isLength(definition.shoulder, SHOULDER);
        annotation { "Name" : "Letters", "Default" : "HJM" }
        definition.letters is string;
        annotation { "Name" : "Side slots", "Default" : true }
        definition.slots is boolean;
        annotation { "Name" : "Print check report", "Default" : false }
        definition.report is boolean;
    }
    {
        const W = definition.width / MM;
        const D = definition.depth / MM;
        const H = definition.height / MM;
        const s = definition.shoulder / MM;
        const t = 2.4;              // wall, 6 lines of a 0.4 nozzle
        const h45 = t * sqrt(2);    // horizontal thickness of a 45 degree wall
        const dz = h45 - t;         // inner breakpoints sit this far from the outer ones
        const Ro = 11;              // outer corner radius
        const Ri = Ro - t;
        const floorT = 4;           // solid floor keeps the centre of gravity low
        const floorR = 8;           // smooth floor-to-wall transition
        const neckH = 2;
        const ext = 0.5;

        // outer breakpoints: shoulder from z1 to z2, neck z2..z3, funnel z3..H-1, then a 1 mm straight rim
        const z3 = H - s - 1;
        const z2 = z3 - neckH;
        const z1 = z2 - s;

        // ================= outer envelope: belly + shoulder, neck, flared funnel =================
        const belly = rrPrism(context, id + "bellyO", 0, 0, W, D, Ro, 0, z2);
        opChamfer(context, id + "shoulderO", {
                    "entities" : qCoincidesWithPlane(qOwnedByBody(belly, EntityType.EDGE), hPlane(z2)),
                    "chamferType" : ChamferType.EQUAL_OFFSETS,
                    "width" : s * MM
                });
        const neck = rrPrism(context, id + "neckO", 0, 0, W - 2 * s, D - 2 * s, Ro - s, z2, z3);
        const flare = rrPrism(context, id + "flareO", 0, 0, W, D, Ro, z3, H);
        opChamfer(context, id + "flareChO", {
                    "entities" : qCoincidesWithPlane(qOwnedByBody(flare, EntityType.EDGE), hPlane(z3)),
                    "chamferType" : ChamferType.EQUAL_OFFSETS,
                    "width" : s * MM
                });
        const body = qUnion([belly, neck, flare]);
        fuse(context, id + "uOuter", body);
        try silent
        {
            opChamfer(context, id + "foot", {
                        "entities" : qCoincidesWithPlane(qOwnedByBody(body, EntityType.EDGE), hPlane(0)),
                        "chamferType" : ChamferType.EQUAL_OFFSETS,
                        "width" : 0.5 * MM
                    });
        }

        // ================= cavity: the same shape offset inward by the wall thickness =================
        const mouthW = W - 2 * s - 2 * t;
        const mouthD = D - 2 * s - 2 * t;
        const cBelly = rrPrism(context, id + "bellyI", 0, 0, W - 2 * t, D - 2 * t, Ri, floorT, z2 - dz);
        filletAt(context, id + "floorF", cBelly, floorT, floorR);
        opChamfer(context, id + "shoulderI", {
                    "entities" : qCoincidesWithPlane(qOwnedByBody(cBelly, EntityType.EDGE), hPlane(z2 - dz)),
                    "chamferType" : ChamferType.EQUAL_OFFSETS,
                    "width" : s * MM
                });
        const cNeck = rrPrism(context, id + "neckI", 0, 0, mouthW, mouthD, Ri - s, z2 - dz - 0.01, z3 + dz + 0.01);
        const fw = s + t - h45 + ext;
        const cFlare = rrPrism(context, id + "flareI", 0, 0, mouthW + 2 * fw, mouthD + 2 * fw, Ri - s + fw, z3 + dz, H + ext);
        opChamfer(context, id + "flareChI", {
                    "entities" : qCoincidesWithPlane(qOwnedByBody(cFlare, EntityType.EDGE), hPlane(z3 + dz)),
                    "chamferType" : ChamferType.EQUAL_OFFSETS,
                    "width" : fw * MM
                });
        cut(context, id + "cCavity", body, qUnion([cBelly, cNeck, cFlare]));

        // soften the outside
        filletAt(context, id + "f1", body, z1, 3);
        filletAt(context, id + "f2", body, z2, 2);
        filletAt(context, id + "f3", body, z3, 2);
        filletAt(context, id + "f4", body, H - 1, 1.5);
        filletAt(context, id + "rimF", body, H, 0.6);

        // ================= tow hitch sitting on the ground: low pull point, nothing to tip the vault =================
        const hw = 16;
        const hOut = 7;
        const hH = 10;
        const yF = -D / 2;
        const hsk = newSketchOnPlane(context, id + "hitchSk", { "sketchPlane" : plane(v3(-hw / 2, 0, 0), vector(1, 0, 0), vector(0, 1, 0)) });
        skPolyline(hsk, "p", { "points" : [v2(yF + 1, 0), v2(yF - hOut + 1.5, 0), v2(yF - hOut, 1.5), v2(yF - hOut, hH), v2(yF + 1, hH), v2(yF + 1, 0)] });
        skSolve(hsk);
        opExtrude(context, id + "hitchEx", {
                    "entities" : qSketchRegion(id + "hitchSk"),
                    "direction" : vector(1, 0, 0),
                    "endBound" : BoundingType.BLIND,
                    "endDepth" : hw * MM
                });
        opDeleteBodies(context, id + "hitchDel", { "entities" : qCreatedBy(id + "hitchSk", EntityType.BODY) });
        const hitch = qCreatedBy(id + "hitchEx", EntityType.BODY);
        try silent
        {
            opFillet(context, id + "hitchF", {
                        "entities" : qCoincidesWithPlane(qOwnedByBody(hitch, EntityType.EDGE), hPlane(hH)),
                        "radius" : 1.5 * MM
                    });
        }
        fuse(context, id + "uHitch", qUnion([body, hitch]));
        const ropeZ = 5;
        cut(context, id + "cRope", body, cylX(context, id + "rope", -hw, hw, yF - 3.8, ropeZ, 1.3));

        // ================= vertical slots on the front and both sides (narrow, balls cannot pass) =================
        const zs0 = floorT + floorR + 1;
        const zs1 = z1 - 3;
        if (definition.slots && zs1 - zs0 > 6)
        {
            const xs = [-12, -6, 0, 6, 12];
            const sideYs = [-12, -6, 0, 6, 12];
            var slotTools = [];
            slotTools = append(slotTools, wallSlots(context, id + "slotsF", plane(v3(0, yF - 1, 0), vector(0, -1, 0), vector(1, 0, 0)), vector(0, 1, 0), xs, zs0, zs1, 3.6, t + 2));
            slotTools = append(slotTools, wallSlots(context, id + "slotsL", plane(v3(-W / 2 - 1, 0, 0), vector(-1, 0, 0), vector(0, -1, 0)), vector(1, 0, 0), sideYs, zs0, zs1, 3.6, t + 2));
            slotTools = append(slotTools, wallSlots(context, id + "slotsR", plane(v3(W / 2 + 1, 0, 0), vector(1, 0, 0), vector(0, 1, 0)), vector(-1, 0, 0), sideYs, zs0, zs1, 3.6, t + 2));
            cut(context, id + "cSlots", body, qUnion(slotTools));
        }

        // ================= letters cut through the back wall =================
        const zL0 = floorT + floorR;
        const zL1 = z1 - 3;
        const maxW = W - 2 * Ro - 4;
        const yB = D / 2;
        try
        {
            const tsk = newSketchOnPlane(context, id + "txtSk", { "sketchPlane" : plane(v3(0, yB + 1, 0), vector(0, 1, 0), vector(-1, 0, 0)) });
            skText(tsk, "t", { "text" : definition.letters, "fontName" : "OpenSans-Bold.ttf",
                        "firstCorner" : v2(-maxW / 2, zL0), "secondCorner" : v2(maxW / 2, zL1) });
            skSolve(tsk);
            opExtrude(context, id + "txtEx", {
                        "entities" : qSketchRegion(id + "txtSk"),
                        "direction" : vector(0, -1, 0),
                        "endBound" : BoundingType.BLIND,
                        "endDepth" : (t + 3) * MM
                    });
            opDeleteBodies(context, id + "txtDel", { "entities" : qCreatedBy(id + "txtSk", EntityType.BODY) });
            const txt = qCreatedBy(id + "txtEx", EntityType.BODY);

            // centre the word on the face and shrink it if it would run into the rounded corners
            const bb = evBox3d(context, { "topology" : txt, "tight" : true });
            const tw = (bb.maxCorner[0] - bb.minCorner[0]) / MM;
            const th = (bb.maxCorner[2] - bb.minCorner[2]) / MM;
            const cx = (bb.maxCorner[0] + bb.minCorner[0]) / 2 / MM;
            const cz = (bb.maxCorner[2] + bb.minCorner[2]) / 2 / MM;
            const k = min(1, min(maxW / tw, (zL1 - zL0) / th));
            const target = v3(0, yB, (zL0 + zL1) / 2);
            opTransform(context, id + "txtMove", { "bodies" : txt, "transform" : transform(target - v3(cx, yB, cz)) });
            opTransform(context, id + "txtScale", { "bodies" : txt, "transform" : scaleUniformly(k, target) });
            cut(context, id + "cTxt", body, txt);
        }
        catch (e)
        {
            println("LETTERS FAILED (try another fontName): " ~ toString(e));
        }

        finishPart(context, body, "Vault_HJM", C_BODY);

        if (definition.report)
        {
            printReport(context, id, "HJM Vault");
            println("MOUTH " ~ round(mouthW * 10) / 10 ~ " x " ~ round(mouthD * 10) / 10 ~ " | FUNNEL TOP " ~ round((mouthW + 2 * (fw - ext)) * 10) / 10 ~ " x " ~ round((mouthD + 2 * (fw - ext)) * 10) / 10 ~ " | BELLY " ~ (W - 2 * t) ~ " x " ~ (D - 2 * t));
            println("ROPE HOLE centre " ~ ropeZ ~ " mm above the ground");
            try
            {
                const vol = evVolume(context, { "entities" : body }) / (MM * MM * MM);
                println("VOLUME " ~ round(vol / 100) / 10 ~ " cm3 | PLA mass about " ~ round(vol * 1.24 / 1000) ~ " g at 100 % infill");
                const cg = evApproximateCentroid(context, { "entities" : body });
                println("CENTROID " ~ fmt(cg) ~ "  (centre of gravity of the empty vault)");
            }
            catch (e)
            {
                println("MASS ERROR: " ~ toString(e));
            }
        }
    }, { width : 52 * millimeter, depth : 54 * millimeter, height : 48 * millimeter, shoulder : 7 * millimeter, letters : "HJM", slots : true, report : false });

// vertical round-ended slots on a wall: sketch on `pl` (u along the wall, v = Z), extruded along dir by depth
function wallSlots(context is Context, id is Id, pl is Plane, dir is Vector, us is array, z0 is number, z1 is number, w is number, depth is number) returns Query
{
    const sk = newSketchOnPlane(context, id + "sk", { "sketchPlane" : pl });
    for (var k = 0; k < size(us); k += 1)
    {
        slotOutline(sk, "s" ~ k, us[k], z0, z1, w);
    }
    skSolve(sk);
    opExtrude(context, id + "ex", {
                "entities" : qSketchRegion(id + "sk"),
                "direction" : dir,
                "endBound" : BoundingType.BLIND,
                "endDepth" : depth * MM
            });
    opDeleteBodies(context, id + "del", { "entities" : qCreatedBy(id + "sk", EntityType.BODY) });
    return qCreatedBy(id + "ex", EntityType.BODY);
}

// one vertical slot with half-round ends, centred on u, from v0 to v1
function slotOutline(sk is Sketch, key is string, u is number, v0 is number, v1 is number, w is number)
{
    const r = w / 2;
    skLineSegment(sk, key ~ "l", { "start" : v2(u - r, v0 + r), "end" : v2(u - r, v1 - r) });
    skArc(sk, key ~ "t", { "start" : v2(u - r, v1 - r), "mid" : v2(u, v1), "end" : v2(u + r, v1 - r) });
    skLineSegment(sk, key ~ "r", { "start" : v2(u + r, v1 - r), "end" : v2(u + r, v0 + r) });
    skArc(sk, key ~ "b", { "start" : v2(u + r, v0 + r), "mid" : v2(u, v0), "end" : v2(u - r, v0 + r) });
}

// ====================== helpers (identical in every FC file) ======================
// 每个辅助函数只在自己的 id 下面建子操作，并返回新实体的 Query。

function v3(x is number, y is number, z is number) returns Vector
{
    return vector(x, y, z) * MM;
}

function v2(x is number, y is number) returns Vector
{
    return vector(x, y) * MM;
}

function hPlane(z is number) returns Plane
{
    return plane(v3(0, 0, z), vector(0, 0, 1), vector(1, 0, 0));
}

// rounded rectangle in a horizontal sketch; needs w > 2r and d > 2r
function roundedRect(sk is Sketch, cx is number, cy is number, w is number, d is number, r is number)
{
    const x0 = cx - w / 2;
    const x1 = cx + w / 2;
    const y0 = cy - d / 2;
    const y1 = cy + d / 2;
    const k = r * (1 - 1 / sqrt(2));
    skLineSegment(sk, "l1", { "start" : v2(x0 + r, y0), "end" : v2(x1 - r, y0) });
    skArc(sk, "a1", { "start" : v2(x1 - r, y0), "mid" : v2(x1 - k, y0 + k), "end" : v2(x1, y0 + r) });
    skLineSegment(sk, "l2", { "start" : v2(x1, y0 + r), "end" : v2(x1, y1 - r) });
    skArc(sk, "a2", { "start" : v2(x1, y1 - r), "mid" : v2(x1 - k, y1 - k), "end" : v2(x1 - r, y1) });
    skLineSegment(sk, "l3", { "start" : v2(x1 - r, y1), "end" : v2(x0 + r, y1) });
    skArc(sk, "a3", { "start" : v2(x0 + r, y1), "mid" : v2(x0 + k, y1 - k), "end" : v2(x0, y1 - r) });
    skLineSegment(sk, "l4", { "start" : v2(x0, y1 - r), "end" : v2(x0, y0 + r) });
    skArc(sk, "a4", { "start" : v2(x0, y0 + r), "mid" : v2(x0 + k, y0 + k), "end" : v2(x0 + r, y0) });
}

// rounded-rectangle prism from z0 to z1
function rrPrism(context is Context, id is Id, cx is number, cy is number, w is number, d is number, r is number, z0 is number, z1 is number) returns Query
{
    const sk = newSketchOnPlane(context, id + "sk", { "sketchPlane" : hPlane(z0) });
    roundedRect(sk, cx, cy, w, d, r);
    skSolve(sk);
    opExtrude(context, id + "ex", {
                "entities" : qSketchRegion(id + "sk"),
                "direction" : vector(0, 0, 1),
                "endBound" : BoundingType.BLIND,
                "endDepth" : (z1 - z0) * MM
            });
    opDeleteBodies(context, id + "del", { "entities" : qCreatedBy(id + "sk", EntityType.BODY) });
    return qCreatedBy(id + "ex", EntityType.BODY);
}

// round holes of radius rh on a hex lattice (pitch) inside a circle R, as cylinders from z0 up by depth
function holeField(context is Context, id is Id, cx is number, cy is number, R is number, pitch is number, rh is number, z0 is number, depth is number) returns Query
{
    const sk = newSketchOnPlane(context, id + "sk", { "sketchPlane" : hPlane(z0) });
    const nr = floor(R / pitch) + 1;
    var n = 0;
    for (var j = -nr; j <= nr; j += 1)
    {
        const hy = j * pitch * 0.8660254;
        const off = (abs(j) % 2) * pitch / 2;
        for (var i = -nr; i <= nr; i += 1)
        {
            const hx = i * pitch + off;
            if (sqrt(hx * hx + hy * hy) <= R - rh)
            {
                skCircle(sk, "h" ~ n, { "center" : v2(cx + hx, cy + hy), "radius" : rh * MM });
                n += 1;
            }
        }
    }
    skSolve(sk);
    opExtrude(context, id + "ex", {
                "entities" : qSketchRegion(id + "sk"),
                "direction" : vector(0, 0, 1),
                "endBound" : BoundingType.BLIND,
                "endDepth" : depth * MM
            });
    opDeleteBodies(context, id + "del", { "entities" : qCreatedBy(id + "sk", EntityType.BODY) });
    return qCreatedBy(id + "ex", EntityType.BODY);
}

function cuboidMM(context is Context, id is Id, x0 is number, y0 is number, z0 is number, x1 is number, y1 is number, z1 is number) returns Query
{
    fCuboid(context, id, { "corner1" : v3(min(x0, x1), min(y0, y1), min(z0, z1)), "corner2" : v3(max(x0, x1), max(y0, y1), max(z0, z1)) });
    return qCreatedBy(id, EntityType.BODY);
}

function cylX(context is Context, id is Id, x0 is number, x1 is number, y is number, z is number, r is number) returns Query
{
    fCylinder(context, id, { "bottomCenter" : v3(x0, y, z), "topCenter" : v3(x1, y, z), "radius" : r * MM });
    return qCreatedBy(id, EntityType.BODY);
}

function cylY(context is Context, id is Id, x is number, z is number, y0 is number, y1 is number, r is number) returns Query
{
    fCylinder(context, id, { "bottomCenter" : v3(x, y0, z), "topCenter" : v3(x, y1, z), "radius" : r * MM });
    return qCreatedBy(id, EntityType.BODY);
}

function cylZ(context is Context, id is Id, x is number, y is number, z0 is number, z1 is number, r is number) returns Query
{
    fCylinder(context, id, { "bottomCenter" : v3(x, y, z0), "topCenter" : v3(x, y, z1), "radius" : r * MM });
    return qCreatedBy(id, EntityType.BODY);
}

// fillet every edge of `body` lying in the plane Z = z; skipped silently if it fails
function filletAt(context is Context, id is Id, body is Query, z is number, r is number)
{
    try silent
    {
        opFillet(context, id, {
                    "entities" : qCoincidesWithPlane(qOwnedByBody(body, EntityType.EDGE), hPlane(z)),
                    "radius" : r * MM
                });
    }
}

// fillet every edge of `body` parallel to dir; skipped silently if it fails
function filletParallel(context is Context, id is Id, body is Query, dir is Vector, r is number)
{
    try silent
    {
        opFillet(context, id, {
                    "entities" : qParallelEdges(qOwnedByBody(body, EntityType.EDGE), dir),
                    "radius" : r * MM
                });
    }
}

// subtract tools from targets; tools are consumed
function cut(context is Context, id is Id, targets is Query, tools is Query)
{
    opBoolean(context, id, { "tools" : tools, "targets" : targets, "operationType" : BooleanOperationType.SUBTRACTION });
}

// union: bodies must overlap or share a face
function fuse(context is Context, id is Id, bodies is Query)
{
    opBoolean(context, id, { "tools" : bodies, "operationType" : BooleanOperationType.UNION });
}

function finishPart(context is Context, body is Query, name is string, c is Color)
{
    const q = qBodyType(body, BodyType.SOLID);
    setProperty(context, { "entities" : q, "propertyType" : PropertyType.NAME, "value" : name });
    setProperty(context, { "entities" : q, "propertyType" : PropertyType.APPEARANCE, "value" : c });
    setAttribute(context, { "entities" : q, "attribute" : { "rptName" : name } });
}

function mc(context is Context, id is Id, owner is Query, origin is Vector, xAxis is Vector, zAxis is Vector, name is string)
{
    opMateConnector(context, id, { "coordSystem" : coordSystem(origin, xAxis, zAxis), "owner" : owner });
    try silent
    {
        setProperty(context, { "entities" : qCreatedBy(id, EntityType.BODY), "propertyType" : PropertyType.NAME, "value" : name });
    }
    setAttribute(context, { "entities" : qCreatedBy(id, EntityType.BODY), "attribute" : { "rptName" : name } });
}

// names set with setProperty cannot be read back during regeneration, so reports use an attribute tag
function rptName(context is Context, ent is Query) returns string
{
    for (var a in getAttributes(context, { "entities" : ent }))
    {
        if (a is map && a.rptName != undefined)
        {
            return a.rptName;
        }
    }
    return "unnamed";
}

function fmt(p is Vector) returns string
{
    return "(" ~ round(p[0] / MM) ~ ", " ~ round(p[1] / MM) ~ ", " ~ round(p[2] / MM) ~ ")";
}

// check report in the FeatureScript console ({ } icon); never makes the feature fail
function printReport(context is Context, id is Id, title is string)
{
    try
    {
        const parts = evaluateQuery(context, qBodyType(qCreatedBy(id, EntityType.BODY), BodyType.SOLID));
        const mcs = evaluateQuery(context, qBodyType(qCreatedBy(id, EntityType.BODY), BodyType.MATE_CONNECTOR));
        println("=== " ~ title ~ " | parts " ~ size(parts) ~ " | connectors " ~ size(mcs) ~ " ===");
        for (var b in parts)
        {
            try
            {
                const bb = evBox3d(context, { "topology" : b, "tight" : true });
                println("PART " ~ rptName(context, b) ~ " | min " ~ fmt(bb.minCorner) ~ " max " ~ fmt(bb.maxCorner));
            }
            catch (e)
            {
                println("REPORT ERROR part: " ~ toString(e));
            }
        }
        for (var m in mcs)
        {
            try
            {
                const cs = evMateConnector(context, { "mateConnector" : m });
                println("MC " ~ rptName(context, m) ~ " | at " ~ fmt(cs.origin) ~ " z " ~ toString(cs.zAxis));
            }
            catch (e)
            {
                println("REPORT ERROR connector: " ~ toString(e));
            }
        }
    }
    catch (e)
    {
        println("REPORT ERROR: " ~ toString(e));
    }
}
