# Scripting

Game logic is written in Lua 5.4. A script is a `.lua` file in the project, attached to an entity through `ScriptComponent`.

```lua
local SPEED = 2.0

function onStart()
    print("hello from " .. entity)
end

function onUpdate(dt)
    local transform = get("TransformComponent")

    transform.position = transform.position + Vector3.new(SPEED * dt, 0, 0)
end
```

- [Script](#script)
- [Callbacks](#callbacks)
- [Components](#components)
- [Types](#types)
- [API](#api)
  - [World](#world)
  - [Body](#body)
  - [Physics](#physics)
  - [Camera](#camera)
  - [Input](#input)
  - [Events](#events)
  - [Game](#game)
  - [Time](#time)
  - [Routines](#routines)
  - [Scene](#scene)
  - [Audio](#audio)
  - [Assets](#assets)
  - [Canvas](#canvas)
- [Modules](#modules)
- [Component reference](#component-reference)
  - [IdentityComponent](#identitycomponent)
  - [TransformComponent](#transformcomponent)
  - [RigidBodyComponent](#rigidbodycomponent)
  - [ColliderComponent](#collidercomponent)
  - [RenderableComponent](#renderablecomponent)
  - [Material](#material)
  - [LightComponent](#lightcomponent)
  - [CameraComponent](#cameracomponent)
  - [EnvironmentComponent](#environmentcomponent)
  - [AudioComponent](#audiocomponent)
  - [CanvasComponent](#canvascomponent)
  - [ScriptComponent](#scriptcomponent)
- [Errors](#errors)

## Script

Every entity runs its own copy of a script, so variables are never shared between two entities with the same file.

| Name | What it is |
|---|---|
| `entity` | id of the entity the script is attached to, a number |
| `get(name)` | component of this entity or `nil`, see [Components](#components) |

The body of a file runs once, right before `onStart`.

Lua libraries `math`, `string`, `table` and `package` are available. `io`, `os` and `coroutine` are not.

`print` writes any values to the console.

## Callbacks

Declare a global function with one of these names and engine calls it. All of them are optional.

| Callback | When |
|---|---|
| `onStart()` | once, before the first update |
| `onFixedUpdate(dt)` | before every physics step, 60 times per second of game time |
| `onUpdate(dt)` | every frame |
| `onLateUpdate(dt)` | every frame, after `onUpdate` of all scripts |
| `onCanvasDraw(canvas)` | every frame, needs visible `CanvasComponent` on the entity |
| `onDestroy()` | entity destroyed, scene changed or game stopped |
| `onCollisionEnter(other, point, normal, depth)` | touch began |
| `onCollisionExit(other)` | touch ended |
| `onTriggerEnter(other, point, normal, depth)` | overlap began, one of the colliders is a trigger |
| `onTriggerExit(other)` | overlap ended |

One frame goes in this order:

```
onStart -> [onFixedUpdate -> physics -> collisions and triggers] -> onUpdate -> routines -> onLateUpdate -> onCanvasDraw
```

- The part in brackets runs zero or more times per frame, depending on how much time has passed
- Order between entities is not defined
- Exit also comes when the other entity is destroyed, `other` is already dead then
- `other` is an entity id, `normal` points away from this entity, `depth` is how far the two overlap
- In `onDestroy` components of the entity are still there

## Components

`get(name)` returns a component of this entity, `world.get(id, name)` of any other. Fields are read and written directly:

```lua
local rigidBody = get("RigidBodyComponent")

rigidBody.mass = 2.0
print(rigidBody.mass)
```

A missing component is `nil`:

```lua
local light = world.get(id, "LightComponent")

if light then
    light.light.intensity = 2
end
```

A component can be kept in a variable. Once its entity is gone, fields read as `nil` and writes do nothing.

Vectors are read as copies, so assign the whole vector:

```lua
transform.position = transform.position + Vector3.new(5, 0, 0)

transform.position.x = 5    -- changes only a copy
```

Choices are written by name:

```lua
rigidBody.motion = "Kinematic"
```

Some fields hold an object of a chosen kind, `nil` until chosen. Assign a name to create it, then fill it in:

```lua
local collider = world.add(id, "ColliderComponent")

collider.shape = "BoxCollider"
collider.shape.size = Vector3.new(1, 2, 1)
```

| Field | Kinds |
|---|---|
| `RenderableComponent.renderable` | `Mesh`, `Sprite` |
| `LightComponent.light` | `AmbientLight`, `DirectionalLight`, `PointLight`, `SpotLight` |
| `ColliderComponent.shape` | `BoxCollider`, `SphereCollider`, `CylinderCollider`, `GroundCollider` |

## Types

| Type | Constructor | Fields |
|---|---|---|
| `Vector2` | `Vector2.new(x, y)` | `x`, `y` |
| `Vector3` | `Vector3.new(x, y, z)` | `x`, `y`, `z` |
| `Vector4` | `Vector4.new(x, y, z, w)` | `x`, `y`, `z`, `w` |
| `Quaternion` | `Quaternion.new(w, x, y, z)` | `w`, `x`, `y`, `z` |

Vectors:

| Operation | What it does |
|---|---|
| `a + b`, `a - b`, `-a` | by axis |
| `a * 2`, `2 * a`, `a / 2` | scales |
| `a * b` | multiplies by axis |
| `a == b` | compares values |
| `a:length()` | length |
| `a:normalize()` | same direction, length of one |
| `a:dot(b)` | dot product |
| `a:cross(b)` | cross product, `Vector3` only |

```lua
local distance = (target - transform.position):length()
```

Quaternions:

| Operation | What it does |
|---|---|
| `Quaternion.fromAxisAngle(axis, angle)` | turn around an axis, in radians |
| `a * b` | turn by `b`, then by `a` |
| `a * vector` | turns a vector |

```lua
local turn = Quaternion.fromAxisAngle(Vector3.new(0, 1, 0), math.rad(90))

transform.rotation = turn * transform.rotation

local forward = transform.rotation * Vector3.new(0, 0, -1)
```

Colors are `Vector3` with `0..1` per channel. Assets are named by path from the project folder, like `"Assets/Textures/Wood.png"`.

## API

### World

| Function | What it does |
|---|---|
| `world.spawn([name])` | new entity with identity and transform, returns id |
| `world.instantiate(path)` | places a prefab, returns id of its root or `nil` |
| `world.clone(id)` | copies an entity with its children, returns id or `nil` |
| `world.destroy(id)` | removes an entity with its children at the end of the frame |
| `world.setParent(id, [parent])` | hangs an entity on another one, without `parent` detaches |
| `world.getChildren(id)` | list of direct children |
| `world.isAlive(id)` | `false` right after `destroy` |
| `world.add(id, component)` | adds a component and returns it, existing one is reused |
| `world.remove(id, component)` | removes a component at once, except identity, transform and script |
| `world.get(id, component)` | component of an entity or `nil` |
| `world.find(name)` | first entity with this name or `nil` |
| `world.findByTag(tag)` | list of entities with this tag |
| `world.findWith(component)` | list of entities having this component |

```lua
local id = world.instantiate("Assets/Prefabs/Cube.prefab")

if id then
    world.get(id, "TransformComponent").position = Vector3.new(0, 6, 0)
end
```

Scripts of a new entity start on the next frame.

`setParent` keeps the entity where it stood in the world, `position` counts from the parent after it:

```lua
world.setParent(sword, entity)
world.get(sword, "TransformComponent").position = Vector3.new(0.5, 0, 0)
```

### Body

Acts on `RigidBodyComponent` of this entity.

| Function | What it does |
|---|---|
| `body.addForce(force)` | pushes until the next physics step |
| `body.addTorque(torque)` | turns until the next physics step |
| `body.addImpulse(impulse)` | changes velocity at once, by impulse divided by mass |

Call `addForce` and `addTorque` from `onFixedUpdate`, otherwise the push depends on frame rate.

Writing `position` or `rotation` of an entity with a body teleports it. Velocity is kept, reset it if the entity should stop:

```lua
function respawn()
    get("TransformComponent").position = Vector3.new(0, 5, 0)
    get("RigidBodyComponent").velocity = Vector3.new(0, 0, 0)
end
```

Do not move a dynamic body this way every frame, gravity keeps adding speed to it. Use a kinematic one with `velocity`.

### Physics

`physics.raycast(origin, direction, distance, [mask])` returns the nearest hit or `nil`.

| Field | What it is |
|---|---|
| `entity` | entity hit |
| `point` | where |
| `normal` | surface direction, against the ray |
| `distance` | from origin |

```lua
local p = get("TransformComponent").worldPosition
local hit = physics.raycast(p, Vector3.new(0, -1, 0), 10)

if hit then
    print("ground in " .. hit.distance)
end
```

- `direction` can be of any length except zero
- The ray sees triggers, and the collider it starts in
- `mask` picks layers by bits, layer `n` is `1 << n`, all layers by default

### Camera

Works with the main `CameraComponent` of the scene, coordinates are the same as in `input.mousePosition()`.

| Function | What it does |
|---|---|
| `camera.ray(x, y)` | returns origin and direction of the ray through a pixel |
| `camera.project(point)` | returns x and y of a world point, `nil` behind the camera |

Both return `nil` without a camera. What is under the mouse:

```lua
function onUpdate()
    local origin, direction = camera.ray(input.mousePosition())
    local hit = origin and physics.raycast(origin, direction, 100)

    if hit and input.isKeyPressed("MOUSE_LEFT") then
        world.destroy(hit.entity)
    end
end
```

### Input

| Function | What it does |
|---|---|
| `input.isKeyDown(key)` | key is held |
| `input.isKeyPressed(key)` | key went down this frame |
| `input.mousePosition()` | returns x and y in pixels, same as on [Canvas](#canvas) |
| `input.mouseDelta()` | returns x and y the mouse moved this frame |
| `input.mouseScroll()` | wheel turn this frame, up is positive |
| `input.setCursorLocked(locked)` | `true` hides the cursor and keeps it in the window |
| `input.isCursorLocked()` | `true` while locked |

Do not check `isKeyPressed` in `onFixedUpdate`, it may skip a frame or run twice in one.

With a locked cursor use `mouseDelta`, position means nothing. The lock is kept on pause and on scene change. In the editor `ESCAPE` frees the cursor until a click on the `Game` panel, `Stop` frees it too.

| Group | Keys |
|---|---|
| Mouse | `MOUSE_LEFT`, `MOUSE_RIGHT`, `MOUSE_MIDDLE` |
| Letters | `A` .. `Z` |
| Digits | `NUM_0` .. `NUM_9` |
| Function | `F1` .. `F12` |
| Arrows | `UP`, `DOWN`, `LEFT`, `RIGHT` |
| Modifiers | `LEFT_SHIFT`, `RIGHT_SHIFT`, `LEFT_CONTROL`, `RIGHT_CONTROL`, `LEFT_ALT`, `RIGHT_ALT` |
| Editing | `SPACE`, `ENTER`, `TAB`, `BACKSPACE`, `DELETE`, `INSERT`, `ESCAPE` |
| Navigation | `HOME`, `END`, `PAGE_UP`, `PAGE_DOWN` |
| Punctuation | `MINUS`, `EQUAL`, `COMMA`, `PERIOD`, `SLASH`, `SEMICOLON`, `APOSTROPHE`, `LEFT_BRACKET`, `RIGHT_BRACKET`, `BACKSLASH`, `GRAVE` |
| Keypad | `KEYPAD_0` .. `KEYPAD_9`, `KEYPAD_ADD`, `KEYPAD_SUBTRACT`, `KEYPAD_MULTIPLY`, `KEYPAD_DIVIDE`, `KEYPAD_DECIMAL`, `KEYPAD_ENTER` |

### Events

Scripts talk by name, without knowing each other.

| Function | What it does |
|---|---|
| `events.on(name, handler)` | subscribes until this entity is destroyed |
| `events.emit(name, ...)` | calls all handlers at once, in order of subscription |

```lua
-- Cube.lua
function onCollisionEnter(other)
    events.emit("cube_hit", 1)
end

-- Hud.lua
local score = 0

function onStart()
    events.on("cube_hit", function(points)
        score = score + points
    end)
end
```

### Game

| Function | What it does |
|---|---|
| `game.pause()` | stops game time, time scale is kept |
| `game.resume()` | starts it again |
| `game.isPaused()` | `true` on pause |
| `game.quit()` | closes the game after this frame, in the editor stops `Play` |
| `game.set(name, value)` | keeps a value between scenes, `nil` removes it |
| `game.get(name)` | kept value or `nil` |
| `game.save(slot)` | writes all kept values to disk, returns `false` on failure |
| `game.load(slot)` | replaces kept values with saved ones, returns `false` if there is no save |

On pause physics, `onFixedUpdate` and `wait` stop, `onUpdate` still runs with `dt` equal to `0`, so a pause menu can read keys:

```lua
function onUpdate(dt)
    if input.isKeyPressed("P") then
        if game.isPaused() then game.resume() else game.pause() end
    end
end
```

Pause is kept when scene changes, call `game.resume()` before leaving to a menu.

```lua
function onStart()
    game.load("slot1")

    local score = game.get("score") or 0
    game.set("score", score + 1)

    game.save("slot1")
end
```

- A value is a number, string, boolean, vector, quaternion or a table of these
- `slot` is any file name, saves are kept per user and separately for every game
- Values that were not saved are gone when the game stops

### Time

| Function | What it does |
|---|---|
| `time.now()` | seconds of game time, follows scale |
| `time.real()` | seconds of real time, ignores scale |
| `time.getScale()` | current speed of the game |
| `time.setScale(scale)` | `1` is normal, `0.5` is half speed |

Both clocks start from zero with the game. Scale is kept when scene changes.

### Routines

A routine is a function that can pause itself and go on later, without counters in `onUpdate`.

| Function | What it does |
|---|---|
| `start(function)` | runs a function as a routine, after `onUpdate` |
| `wait([seconds])` | pauses the routine, without `seconds` until the next frame |

```lua
function onStart()
    start(function()
        while true do
            wait(2)
            world.instantiate("Assets/Prefabs/Enemy.prefab")
        end
    end)
end
```

- `wait` works only inside a routine, callbacks have to call `start` first
- `wait` counts game time, so it follows scale and stops on pause
- Routines of an entity stop when it is destroyed
- A loop without `wait` never ends and freezes the game

### Scene

| Function | What it does |
|---|---|
| `scene.load(path)` | replaces the scene before the next frame |
| `scene.current()` | path of the current scene |

### Audio

`audio.play(path, [volume], [pitch])` plays a sound once, `volume` and `pitch` are `1` by default:

```lua
function onCollisionEnter(other, point, normal, depth)
    audio.play("Assets/Sounds/Hit.wav", 0.5, 0.9 + math.random() * 0.2)
end
```

Good for short effects. Such a sound cannot be stopped, it plays on pause and through a scene change.

Music and everything that has to be stopped goes to [AudioComponent](#audiocomponent):

```lua
local music = get("AudioComponent")

music.sound = "Assets/Sounds/Boss.mp3"
music.loop = true
music.playing = true
```

Formats are `wav`, `mp3` and `flac`.

### Assets

`assets.loadTexture(path)` starts loading a texture in background and keeps it in memory while the result is held.

| Field | What it is |
|---|---|
| `key` | path of the texture |
| `ready` | `true` once loaded |

Use it to load ahead a texture you will switch to later, so there is no blink.

### Canvas

Drawing from a script is the only way to build UI, there are no ready-made widgets in the editor.

Canvas comes to `onCanvasDraw` of an entity with `CanvasComponent`. Coordinates are pixels, `(0, 0)` is the top left corner.

| Function | What it does |
|---|---|
| `canvas:rect(x, y, width, height, r, g, b, [a])` | filled rectangle |
| `canvas:image(path, x, y, width, height, [a])` | picture, white rectangle until loaded |
| `canvas:text(font, text, x, y, size, r, g, b, [a])` | text, `x, y` is its top left corner, nothing until font is loaded |
| `canvas:measure(font, text, size)` | returns width and height of text, zeros until font is loaded |
| `canvas:size()` | returns width and height of the screen |

```lua
local FONT = "Assets/Fonts/PressStart2P.ttf"

function onCanvasDraw(canvas)
    local width, height = canvas:size()
    local textWidth, textHeight = canvas:measure(FONT, "PAUSED", 32)

    canvas:rect(0, 0, width, height, 0, 0, 0, 0.5)
    canvas:text(FONT, "PAUSED", (width - textWidth) / 2, (height - textHeight) / 2, 32, 1, 1, 1)
end
```

A button is a rectangle with the mouse over it:

```lua
local function button(canvas, x, y, width, height)
    local mouseX, mouseY = input.mousePosition()
    local hovered = mouseX >= x and mouseX < x + width and mouseY >= y and mouseY < y + height
    local color = hovered and 0.4 or 0.2

    canvas:rect(x, y, width, height, color, color, color)

    return hovered and input.isKeyPressed("MOUSE_LEFT")
end
```

Later calls draw over earlier ones. Between entities `CanvasComponent.order` decides, lower goes first.

## Modules

Shared code is loaded with `require`, path goes from the project folder with dots:

```lua
-- Assets/Scripts/Math.lua
local Math = {}

function Math.lerp(a, b, t)
    return a + (b - a) * t
end

return Math
```

```lua
local Math = require("Assets.Scripts.Math")
```

- A module sees everything except what belongs to an entity: `entity`, `get`, `body`, `events` and `start`. Pass them in, like `Module.update(entity)`
- A module is loaded once and shared by all scripts
- Every `Play` loads modules anew, with fresh data and latest changes in files

## Component reference

Values in brackets are defaults of a component added from script. Choice is a string with one of the listed names.

### IdentityComponent

| Field | Type | What it is |
|---|---|---|
| `name` | string | name in the scene tree |
| `tag` | string | label for `world.findByTag` |

### TransformComponent

| Field | Type | What it is |
|---|---|---|
| `position` | Vector3 | relative to parent |
| `rotation` | Quaternion | relative to parent |
| `scale` | Vector3 | relative to parent |
| `worldPosition` | Vector3 | in the world |
| `worldRotation` | Quaternion | in the world |
| `parent` | number | id of the parent, `0` if none, read only, see `world.setParent` |

Entity looks along its negative Z. Cameras and spot lights point there, directional light shines from there.

### RigidBodyComponent

| Field | Type | What it is |
|---|---|---|
| `motion` | choice | `Dynamic`, `Kinematic`, `Static` (`Dynamic`) |
| `mass` | number | (`1`) |
| `velocity` | Vector3 | units per second |
| `angularVelocity` | Vector3 | radians per second |
| `linearDamping` | number | slows movement (`0`) |
| `angularDamping` | number | slows rotation (`0.8`) |
| `continuous` | boolean | keeps a fast body from flying through walls (`false`) |
| `freezePositionX`, `freezePositionY`, `freezePositionZ` | boolean | locks movement along the axis (`false`) |
| `freezeRotationX`, `freezeRotationY`, `freezeRotationZ` | boolean | locks rotation around the axis (`false`) |

Dynamic body is moved by forces and collisions. Kinematic one moves only by its `velocity` and pushes others. Static one never moves.

### ColliderComponent

| Field | Type | What it is |
|---|---|---|
| `shape` | object | see below |

A collider holds others only together with a body, so floor and walls need a static `RigidBodyComponent`. Without a body it only reports touches.

Any shape:

| Field | Type | What it is |
|---|---|---|
| `offset` | Vector3 | shift from the entity |
| `rotation` | Quaternion | turn from the entity |
| `trigger` | boolean | reports overlaps, does not push (`false`) |
| `layer` | number | layers it is on, by bits (`1`) |
| `mask` | number | layers it collides with, by bits (`-1`, all), both colliders have to agree |
| `material.friction` | number | `0` slides freely (`0.5`) |
| `material.restitution` | number | bounciness, `1` keeps all speed (`0`) |

By shape:

| Shape | Fields |
|---|---|
| `BoxCollider` | `size` (`1, 1, 1`) |
| `SphereCollider` | `radius` (`0.5`) |
| `CylinderCollider` | `radius` (`0.5`), `height` (`1`) |
| `GroundCollider` | none, endless floor at the height of its entity |

### RenderableComponent

| Field | Type | What it is |
|---|---|---|
| `renderable` | object | see below |

Any renderable:

| Field | Type | What it is |
|---|---|---|
| `origin` | Vector3 | point of the model placed at entity position |
| `material` | object | see [Material](#material) |

`Mesh`:

| Field | Type | What it is |
|---|---|---|
| `model` | string | path to a model |

`Sprite`, its picture is `material.diffuse.texture.texture`:

| Field | Type | What it is |
|---|---|---|
| `shape` | choice | `Quad`, `Circle` (`Quad`) |
| `source` | choice | `Single` picture or `Sheet` (`Single`) |
| `frames` | Vector2 | columns and rows of the sheet (`1, 1`) |
| `frame` | number | frame shown, from zero, left to right and top down, goes round past the last one |
| `sheetSize` | Vector2 | pixels, zero until loaded, read only |
| `frameSize` | Vector2 | pixels, zero until loaded, read only |

### Material

Reached through `renderable.material`.

| Field | Type | What it is |
|---|---|---|
| `shading` | choice | `Lit`, `Unlit` (`Lit`, sprite `Unlit`) |
| `diffuse.color` | Vector3 | main color |
| `diffuse.texture` | object | texture slot |
| `specular.color` | Vector3 | highlight color |
| `specular.texture` | object | texture slot |
| `specular.shininess` | number | sharpness of the highlight (`32`) |
| `normal.texture` | object | texture slot |
| `emissive.color` | Vector3 | own light |
| `emissive.texture` | object | texture slot |
| `settings.alphaMode` | choice | `Opaque`, `Mask`, `Blend` (`Opaque`, sprite `Blend`) |
| `settings.alphaCutoff` | number | threshold for mask (`0.5`) |
| `settings.doubleSided` | boolean | shows back sides (`false`) |

Texture slot:

| Field | Type | What it is |
|---|---|---|
| `texture` | string | path to a picture |
| `filter` | choice | `Smooth`, `Pixel` (`Smooth`) |
| `wrapU`, `wrapV` | choice | `Repeat`, `Clamp`, `Mirror` |
| `flipU`, `flipV` | boolean | mirrors the picture |
| `tiling` | Vector2 | how many times it repeats |
| `offset` | Vector2 | shift of the picture |

```lua
local material = get("RenderableComponent").renderable.material

material.diffuse.color = Vector3.new(1, 0, 0)
material.diffuse.texture.texture = "Assets/Textures/Wood.png"
```

### LightComponent

| Field | Type | What it is |
|---|---|---|
| `light` | object | see below |

| Field | Type | What it is |
|---|---|---|
| `color` | Vector3 | (`1, 1, 1`) |
| `intensity` | number | (`1`) |
| `shadow` | boolean | casts shadows, `DirectionalLight` and `SpotLight` only (`false`) |
| `range` | number | `PointLight` (`20`) and `SpotLight` (`30`) only |

A scene shows one directional, three point and three spot lights, the rest are ignored.

### CameraComponent

| Field | Type | What it is |
|---|---|---|
| `projection` | choice | `Perspective`, `Orthographic` (`Perspective`) |
| `fov` | number | vertical angle in degrees, perspective only (`60`) |
| `height` | number | height of the view in units, orthographic only (`10`) |
| `near`, `far` | number | visible range (`0.1`, `500`) |
| `main` | boolean | the one used, first found if none is marked (`false`) |

### EnvironmentComponent

| Field | Type | What it is |
|---|---|---|
| `background` | choice | `Color`, `Skybox` (`Color`) |
| `color` | Vector3 | background color |
| `layout` | choice | skybox as one `Cross` picture or six `Faces` (`Cross`) |
| `texture` | string | cross picture |
| `right`, `left`, `top`, `bottom`, `front`, `back` | string | faces |

### AudioComponent

| Field | Type | What it is |
|---|---|---|
| `sound` | string | path to a sound |
| `volume` | number | `0` is silence (`1`) |
| `pitch` | number | speed and height together, `2` is an octave up (`1`) |
| `loop` | boolean | starts again at the end (`false`) |
| `playing` | boolean | `false` stops, `true` goes on from `time`, becomes `false` at the end (`true`) |
| `time` | number | seconds from the start, write to move, a new `sound` resets it |

Heard the same from anywhere. Stops on pause and with its entity.

Music goes on in the next scene from the same place:

```lua
function onStart()
    get("AudioComponent").time = game.get("music") or 0
end

function onDestroy()
    game.set("music", get("AudioComponent").time)
end
```

### CanvasComponent

| Field | Type | What it is |
|---|---|---|
| `order` | number | lower draws first (`0`) |
| `visible` | boolean | (`true`) |

### ScriptComponent

| Field | Type | What it is |
|---|---|---|
| `script` | string | path to a script |

One entity runs one script. Changes in a script file apply on the next `Play`.

## Errors

Errors go to the console with file and line. The part that failed is disabled until restart, the rest of the game keeps running:

- `script failed`: whole script
- `script error in onUpdate`: only this callback
- `event handler failed on hit`: only this handler
- `script error in routine`: only this routine

Common errors:

- `X has no field y`: typo in a field name
- `field x expects ...`: wrong type or unknown choice
- `field x is read only`: write to a read only field
- `bad argument #1 to 'addForce'`: wrong argument of a function
- `attempt to index a nil value`: missing component or entity
- `wait works only inside routine`: `wait` without `start`
- `cannot keep function`: wrong value in `game.set`
- `TransformComponent cannot be removed`: `world.remove` of a required component

Warnings do not interrupt the script:

- `unknown component`, `unknown key`: typo in a name
- `file missing`, `script load failed`, `sound load failed`, `prefab load failed`, `scene load failed`: wrong path or broken file
- `save failed`, `save is broken`: file could not be written or read
- `event recursion limit reached`: event emitted in a circle
