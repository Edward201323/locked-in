# The Studio style: a guide for agents

Read this before you add an object to the scene, or change how Studio draws
one. It says what the look is, how to add an object that fits it, what breaks,
and why the renderer is built the way it is.

Facts marked **(tested)** were checked by rendering them. The rest was read
from the code. If this file and the code disagree, the code is right: fix this
file.

## 1. The look

A product photograph of the arm: one soft main light, a fainter one from
behind, a desk board on seamless light grey paper, a real lens and film.

Rules that hold it together:

1. **Everything is lit by the same light.** Never give an object its own
   light, glow, or a shadow painted on. If it looks wrong, fix its material or
   its shape.
2. **No pure colours.** White plastic here is 0.80, black is 0.02. Real things
   are never 1 or 0, and a pure colour looks like a computer picture at once.
3. **No sharp edges.** Give every edge a small bevel (1 mm on a 4 cm box). The
   thin highlight it catches is much of what makes an object look real.
4. **Tones stay apart.** White arm, dark table, mid grey paper. An object as
   dark as the table or as light as the paper disappears.
5. **Nothing may flicker.** Two pictures of a still pose are identical. Do not
   use random numbers that change from frame to frame, or blend with the
   frame before.
6. **Sizes are real.** Everything is in metres, and blur, shadows and textures
   are worked out from true sizes.

## 2. Adding an object

Studio draws whatever is in `frame.items`. An object is a mesh, a place, a
material and a role. These steps were **(tested)** with a matte red box, a
steel cylinder and a thin card: on the table, beside it on the paper, and
touching the arm's base.

**Step 1. Give it `Role::Object`.**

> Do not skip this. `DrawItem::role` starts as `Printed`, and Studio paints
> everything `Printed` white with print lines, **whatever colour you set**
> **(tested)**. `Servo` paints it black and draws a servo's label on it.
> `Marker` keeps its colour, but through a curve made for the drag ball.

**Step 2. Set its material.** Studio uses all three values of an object:

- `color` is a screen colour. `photographed()` raises it to 2.2, as the Isaac
  style does, so one colour suits both styles.
- `roughness`, kept between 0.1 and 1.
- `metallic`: 0 for everything but bare metal, 1 for that. Painted or
  lacquered metal is 0.

**Step 3. Make it, once.** In `src/main.cpp`, next to where `platform` and
`marker` are made:

```cpp
DrawItem box;
const double size = 0.04, bevel = 0.001;
box.mesh = renderer.addMesh(makeSlab(size, size, size, 2 * bevel, bevel));
box.model = translation({0.24, 0.10, floorZ + size});  // a slab's origin is in the middle of its top
box.material.color = {0.75, 0.13, 0.10};
box.material.roughness = 0.45;  // steel: color {0.80, 0.79, 0.77}, roughness 0.32, metallic 1
box.role = Role::Object;
```

**Step 4. Draw it, every frame.** After `items.push_back(platform);` add
`items.push_back(box);`. For an object on the paper, use `floorZ -
kPlatformHeight` in place of `floorZ`. To move it, change `box.model` first. Studio notices
and works the shadows out again.

That is all. Shadows on the table, the arm and the paper, its reflection in
the table, focus blur and film come by themselves.

What a mesh must have:

- Triangles with a position and a normal for each corner, six floats
  (`Mesh::vertices`), in metres. Smooth normals on round shapes, separate ones
  across hard edges.
- `mesh.low` and `mesh.high` set. Shadows and openness depend on them; the
  `make...` functions in `src/shapes.cpp` and the STL loader set them.
- No holes in the surface. Shadows are cast by the shape itself.

Add meshes before the first frame. Studio prepares each one the first time it
sees it (`prepareMeshes`), and a big one could make that frame late.

**This only draws the object.** Nothing here makes the arm bump into it, pick
it up or avoid it.

## 3. Materials

Linear colours, as the shaders use them:

| Thing | Colour | Roughness | Where |
| --- | --- | ---: | --- |
| White printed plastic | 0.80, 0.788, 0.755 | 0.50 | `photographed()` |
| Black servo plastic | 0.017, 0.0185, 0.022 | 0.54 | `photographed()` |
| Servo label | as the servo, with a red edge | 0.30 | `servoCase()` |
| Screws (steel) | mirror 0.90, 0.88, 0.85 | 0.42 | `kArmFragment` |
| Servo horns and pins | mirror 0.62, 0.61, 0.59 | 0.34 | `kArmFragment` |
| Table top (linoleum) | 0.115, 0.118, 0.122 | 0.27 | `kTableColor`, `kTableFragment` |
| Table edge (birch plywood) | 0.620, 0.480, 0.325 and 0.450, 0.325, 0.205 | 0.27, half as shiny | `plywood()` |
| Paper | 0.385, 0.385, 0.394 | matte | `kPaperColor` |

Choosing one for a new object:

- Start from a photograph of the real thing on grey, not from imagination.
- Matte plastic, card, wood: 0.45 to 0.6. Satin: 0.3 to 0.4. Glossy plastic:
  0.15. Brushed metal: 0.25 to 0.4. The arm's own parts are kept between 0.3
  and 0.7, objects between 0.1 and 1.
- Keep the brightest channel of the linear colour under about 0.8 and the
  darkest above about 0.01.

**Metal.** An object's metal is drawn as the screws are: no colour of its own,
only a tinted mirror. A mirror is no better than what it shows, so a metal
object also looks up the light on the table and the paper below it
(`fromBelow()`), and shows the things near it (`neighboursSeen()`): other
objects, the table's edge and the arm's foot. Each stands in as the box around
it, in one colour. That is enough for a streak of red beside a red box, and too
little for a mirror: a chrome ball would show boxes. The arm above its foot is
not in it, only as an even grey.

Not there yet:

- **Glass or anything see-through.** Light is worked out for one surface per
  pixel, so this needs a pass of its own.
- **Pictures on a surface.** Meshes have no texture coordinates. Patterns are
  worked out from the position, as `linoleum()` and `servoCase()` do.

## 4. Limits: what was built for the arm only

Objects are lit and cast shadows in the same way as the arm (`isLit()`). That
is why a new one works at once, and also why these things happen:

| What you do | What happens | What to do |
| --- | --- | --- |
| Put it on the paper, more than 0.9 m from the table's middle | The paper starts to curve up there (`kPaperFlat`), and contact shadows are worked out for flat paper (not tested) | Keep objects nearer |
| Put objects on the paper far from each other | They share one contact shadow picture of 512 x 512 (`kContactSize`), so shadows get blurrier the further apart they are | Raise `kContactSize`, or keep them together |
| Move an object that stands on the paper, every frame | The contact shadows are worked out again each time: about 1.7 ms **(tested)**. Standing still they cost nothing | Fine for one that moves now and then |
| Put it far from the arm | All shadows get coarser. One light tile has to cover everything, from the arm to the object. A box 1.2 m away changed 6% of a close-up of the arm, by up to 71 levels **(tested)** | Keep objects on the table, or give far ones shadow maps of their own |
| Make it very thin | Shadows use a simplified mesh, with cells of 2.5 mm (softboxes) and 9 mm (dome). Thinner parts can lose some shadow. Plates of 1.5 mm still looked right **(tested)** | Look at it up close. If needed, use smaller cells in `prepareMeshes()` |
| Give it a strong colour | Metal next to it shows it, but nothing else is tinted by it: `kArmGlow` says all bounced light is white plastic's | Accept it, or make the glow depend on the object |
| Put more than 32 things near metal | `showNeighbours()` stops at `kMostNeighbours`, objects first | Raise it in both places |
| Make it hollow, like a cup | Openness is kept per corner, so big triangles inside a hollow shade badly (not tested) | Divide the inside into smaller triangles |
| Expect it to be in focus | Focus follows `Role::Printed` parts only | Add your role to the focus loop in `render()` |

Things that recognise the SO-101 itself. They do nothing for other objects, and
quietly stop working if the arm's files change:

- `screwsOf()` in `screws.cpp` finds a part by its **number of triangles**, and
  has the screws' places in millimetres. No match, no screws.
- `servoMetal()` and `servoCase()` use positions in the servo's own model.
- `printDirection()` guesses how a part lay in the 3D printer.
- `kAim` in `light_rig.cpp` (and `kFrom` in `shaders.h`) is the point the
  lights are aimed at: 0.08, 0, 0.12.

Numbers that are written down twice and must be changed together:

- `kSoftboxPoints`, `kLightPoints` and `kBelowFrom` in `light_rig.h` and `kLights`
- The part of its width that neighbouring points of the main softbox are apart
  follows from `kLampPart` through `kPointsApart` in `studio.cpp`. Change the
  number of points and the 0.075 in it must change too
- `kMostNeighbours`, in `studio.cpp` and `kNeighbours`
- The size of the paper's light, `kPaperLightSize`, and the level 5 that
  `fromBelow()` and `neighboursSeen()` read it at: twice the size, one level more
- The tile counts, 8 x 6 and 16 x 8, in `studio.cpp` and in `seen()` and
  `heightInTheWay()`
- The table's corner, 0.03, in `placeTable()` and `kTableCorner`
- The dome's light, in `domeRadiance()` and in `studio()` in `kStudioFragment`

## 5. How a frame is drawn

`StudioStyle::render()` in `studio.cpp`. The shaders are in `shaders.h`.

**Once, at the start**

- `lightPoints()`: 176 points stand for all the light. 40 on the main softbox
  (on the middle 35% of its width and height, `kLampPart`: see section 6),
  8 on the second, 96 on a dome (the room), and 32 below (light coming back
  from table and paper).
- `drawStudio()`: what a reflection sees of the studio, for six roughnesses.
- For each mesh, `prepareMeshes()`: duplicate corners merged, two simplified
  copies for shadows, and **openness**, how much of the outside each corner
  sees. That darkens holes the shadow maps are too coarse for.

**When something other than the camera moved**

1. `castShadows()`: one small shadow map for each of the 176 points. Many
   points, each with a hard shadow, add up to soft shadows, dark corners and
   bounced light at once, without noise.
2. `lightTableAndPaper()`: the light on the table and paper, into textures.
   Table shadows are blurred by the height of what casts them: sharp where an
   object stands, soft further away. The paper has two: its own light with the
   table's shadow, fine and worked out once, and the arm's shadow, coarse and
   blurred widely on purpose, because the arm is far above it.
3. `castContacts()`: only for objects standing on the paper, and only when one
   of them moved. They get shadow maps of their own, without the arm, and a
   picture of how much light passes them. Blurred like the table's shadows, it
   is what makes them stand on the paper instead of floating.

**Every frame**

4. `lightArm()`: the shape of everything on the table, then the light on it.
   Each pixel uses a quarter of the points, and 2 x 2 neighbours share them.
   Below the table's top, the table itself shades too (`pastTable()`).
5. `lightArm()` again, mirrored and at a third of the size: the reflection.
6. The picture: arm and objects, then table, then paper. The 10 cm grid
   (`Scene::tableGrid`, `printedGrid()`) is ink in the table's colour, put on
   before any light, so shadows and reflections fall over it. Alpha holds how much
   each pixel is out of focus.
7. Develop: focus blur, a little glow, darker corners, the film curve, grain.

## 6. How it got here, and what failed

It took twelve rounds of rendering, comparing with photographs and fixing the
biggest difference. Then a second agent that had not seen the work listed what
gave it away, and that list was worked through.

| Tried | What was wrong | What replaced it |
| --- | --- | --- |
| Light points in neat rows | Striped shadows | Points spread unevenly (`addSoftbox`) |
| Large main softbox | Shadows dissolved into clouds | A smaller one with about the same power |
| One blur for all shadows | Overlapping copies of the arm far from it | Blur by the height of what casts the shadow |
| Table as light as the paper | Nothing stood out | A darker table. One of the biggest improvements |
| The model's own white and black | Looked like a computer picture | The measured colours in `photographed()` |
| Servo cables | They could pass through the arm in some poses | Removed. Do not add them back unless you can rule that out |
| 224 light points, every mesh as it came | 15 to 18 ms a frame | 176 points, merged corners, light kept while nothing moves |

Later, shadows were made clear enough to judge the gripper's height by, and
objects got materials and a place on the paper:

| Tried | What was wrong | What replaced it |
| --- | --- | --- |
| The main softbox lighting the scene from 100%, 70% and 50% of its width | From 6 cm up, the gripper's shadow was a cloud or hard to find | 35%: the fingers show at 6 cm and the tip still at 12 cm, with soft edges. The power and the highlights are those of the whole box |
| One look into the shadow map for each softbox point, on the arm | Light through a gap in the arm became a patch of separate dots | Four looks, 2.5 mm to the side (`kLookBeside`) |
| Those four looks everywhere | Small holes in shaded faces glowed: from inside, one looked out into the light | Only where there is room around the point (the alpha of the shape pass) |
| The table's shadow in the same 288 x 288 texture as the arm's | With clearer shadows its round corners turned into steps | A texture of its own, 1152 x 1152 |
| Metal that reflects only the painted studio | Flat grey below the horizon | It looks up the light on the table and paper |
| Metal that finds its neighbours in the shadow maps | A hard-edged square patch | Boxes around the neighbours, with edges as soft as the metal is rough |
| Boxes around all parts of the arm as well | A pile of slabs on top of a steel cylinder | Only the arm's foot |
| Contact shadows worked out with the arm's, whenever the arm moved | 1.7 ms more for each frame | Their own shadow maps, kept while those objects stand still |
| Grid ink at 55% | The first thing one saw | 42% (`kInkOpacity`) |

A third agent, shown only pictures from before and after this and the
photographs below, found the glowing holes, the stepped corners and that steel
showed no colours. What it also found, and what is still there: fine hatching on
shaded undersides and broken-looking bits round the base joint (shadow maps too
coarse for them), single light pixels along the table's lower edge, a seam in the
plywood at the rounded corners, a round recess on the base that is hard to see in
the light, and no red tint on a white part next to a red box.

What still gives it away: no cables or circuit board, plastic without a single
flaw, a large empty table (an object on it helps), and blacks weaker than a
photograph's.

## 7. Speed

Everything must fit the screen's refresh: 8.3 ms at 120 Hz, 5.5 ms at 180 Hz.

```sh
SO101_HIDDEN=1 simulator/build/simulator --style studio --pose 25 -20 35 20 0 0.45 --size 2560 1440 --bench 300
```

`--size` is in points: on a Retina screen use `--size 1280 720` for the same
2560 x 1440 pixels. The line it prints says how many it drew.

On an Apple M5 Pro, medians of five runs, with another simulator open beside
it: 4.0 ms, the same with the grid on, and 4.2 ms with three objects, one of
them steel, on the table or beside it. Before objects, clearer shadows and the
grid it was 3.8. 95% of frames took less than 6.4 ms, before as well as now.
Aim for a median under 4.5 ms. Other programs disturb this test, so run the old
and the new version in turns and compare those.

The cost grows with triangles, because the simplified meshes are drawn once for
each light point. Use as few as the shape needs.

## 8. Checking a new object

Run from the project folder. `SO101_HIDDEN=1` keeps windows from opening.

```sh
export SO101_HIDDEN=1
SIM="simulator/build/simulator --style studio --size 1280 800 --after 1"

# the three standard views, then from above and from low down (use bash)
$SIM --pose 25 -20 35 20 0 0.45   --camera 0.62 -0.62 0.40 0.10 0 0.12 38 --screenshot A_reach.png
$SIM --pose 0 -100 95 70 0 0.05   --camera 0.55 0.50 0.22 0.05 0 0.06 38  --screenshot B_rest.png
$SIM --pose -40 -45 -15 60 60 0.8 --camera 0.10 -0.95 0.55 0.08 0 0.15 38 --screenshot C_high.png
$SIM --pose 0 0 0 0 0 0.2         --view 0 89                             --screenshot D_top.png
$SIM --pose 60 30 -60 -40 30 1    --view -120 5                           --screenshot E_low.png
```

`--camera` is where the eye is (x y z), what it looks at (x y z) and the angle
of view. Take a close one of the object too. **Open every picture and look at
it.** Ask:

- Is it the colour you meant, or white?
- Does it stand on the table, with a dark line of shadow where they touch?
- Does the table reflect it?
- Do its edges catch the light?
- Does it stand out from what is behind it?
- Does the arm look the same as before? Without objects or the grid, the
  pictures should be byte for byte the same as before your change.
- On the paper, is there a line of shadow under it, or does it float?
- Does it also look right with `--style isaac`?

If you changed lights or shadows, put the gripper 1, 6, 12 and 20 cm above the
same spot. Its shadow alone should tell you which is which. If you changed the
table, look at it with `--grid` too, from close by, far away and low down.

Then run the speed test above, and `python tests/run_tests.py`.

## 9. Moving this style to another project

It needs these besides its own folder:

- `src/styles/style.h`, `style.cpp`, `gl_tools.h`, `gl_tools.cpp`
- `src/scene.h`, and `Vec3`, `Mat4` and `Mesh` from `src/math3d.h` and `src/stl.h`
- What `Renderer` in `src/renderer.cpp` does: upload meshes, call `init()` once,
  and call `resetState()` before and after `render()`
- OpenGL 4.1. The includes are for macOS (`<OpenGL/gl3.h>`)
- An item with `Role::Platform`: table and paper take their size and height
  from it. Up is +z

With another robot, go through "Things that recognise the SO-101" above.

## 10. Reference photographs

For study only. Do not copy them into the project.

- [Two SO-101 arms on a grey glossy table](https://3dprintingindustry.com/app/uploads/2025/04/GpoK3HQW4AAZ_Xb.jpeg): the main reference for materials and reflection
- [Braun T4 radio on grey paper](https://commons.wikimedia.org/wiki/File:Braun-t4-transistor-radio-design-dieter-rams-only-once-shop-4.jpg): the main reference for the backdrop and soft shadows
- [White controller on graded grey](https://commons.wikimedia.org/wiki/File:Wii-Classic-Controller-White.jpg): white plastic
- [Black controller under softboxes](https://commons.wikimedia.org/wiki/File:Nintendo-Switch-Pro-Controller-FL.jpg): black plastic
- [Dobot MG400](https://a.pololu-files.com/picture/0J12785.1200.jpg): a desktop robot arm in a shop's photograph
- Seeed Studio's photographs of the SO-101: [white arm](https://media-cdn.seeedstudio.com/cdn-cgi/image/format=jpeg%2Cwidth=1600%2Cquality=92/media/catalog/product/4/-/4-100046482-so-arm-101-assembled-kit-pro.jpg), [wrist](https://media-cdn.seeedstudio.com/cdn-cgi/image/format=jpeg%2Cwidth=1600%2Cquality=92/media/catalog/product/6/-/6-100046482-so-arm-101-assembled-kit-pro_2_.jpg), [layer lines](https://media-cdn.seeedstudio.com/cdn-cgi/image/format=jpeg%2Cwidth=1600%2Cquality=92/media/catalog/product/8/-/8-100046482-so-arm-101-assembled-kit-pro.jpg), [black arm](https://media-cdn.seeedstudio.com/cdn-cgi/image/format=jpeg%2Cwidth=1600%2Cquality=92/media/catalog/product/5/-/5-100046482-so-arm-101-assembled-kit-pro.jpg), [on a wooden table](https://media-cdn.seeedstudio.com/cdn-cgi/image/format=jpeg%2Cwidth=1600%2Cquality=92/media/catalog/product/s/o/so-arm-101_2.jpg)
