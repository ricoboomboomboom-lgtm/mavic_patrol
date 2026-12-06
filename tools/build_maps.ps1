# Builds the ten 500 m demonstration worlds. UTF-8 with BOM so Windows PowerShell 5
# keeps the Russian titles. Run: powershell -NoProfile -File tools\build_maps.ps1
$ErrorActionPreference = 'Stop'
[System.Threading.Thread]::CurrentThread.CurrentCulture = [Globalization.CultureInfo]::InvariantCulture
$Root = Split-Path -Parent (Split-Path -Parent $MyInvocation.MyCommand.Path)
$WorldDir = Join-Path $Root 'worlds'
$script:b = $null
$script:ground = $null
$script:rng = $null
$script:keep = $null
$script:foot = $null
$script:phys = $null
$script:visual = $null
$script:built = $null
$script:trees = 0
$script:nearest = 999.0
$script:nearestWhat = ''

$Robot = @'
Mavic2Pro {
  translation 0 0 0.1
  controller "mavic_manual"
  window "mavic_panel"
  supervisor TRUE
  bodySlot [
    Accelerometer {
    }
    Altimeter {
    }
    DistanceSensor {
      name "ahead"
      type "laser"
      translation 0.22 0 0.02
      aperture 0.01
      numberOfRays 1
      lookupTable [ 0 0 0, 30 30 0 ]
    }
    DistanceSensor {
      name "below"
      type "laser"
      translation 0 0 -0.05
      rotation 0 1 0 1.5708
      aperture 0.05
      numberOfRays 1
      lookupTable [ 0 0 0, 40 40 0 ]
    }
    DistanceSensor {
      name "slope"
      type "laser"
      translation 0.24 0 0.03
      rotation 0 1 0 0.25
      aperture 0.02
      numberOfRays 1
      lookupTable [ 0 0 0, 2.5 0 0, 2.51 2.51 0, 40 40 0 ]
    }
  ]
  cameraSlot [
    Camera {
      width 400
      height 240
      near 0.2
    }
  ]
}
'@

function L([string]$s) { [void]$script:b.Append($s).Append("`n") }
function Unit { return $script:rng.NextDouble() }
function Pick([int]$a, [int]$c) { return $script:rng.Next($a, $c) }

function Reset-Scene([int]$seed) {
  $script:b = New-Object System.Text.StringBuilder
  $script:ground = $null
  $script:rng = [Random]::new($seed)
  $script:keep = New-Object System.Collections.Generic.List[object]
  $script:foot = New-Object System.Collections.Generic.List[object]
  $script:phys = New-Object System.Collections.Generic.List[object]
  $script:visual = New-Object System.Collections.Generic.List[object]
  $script:built = New-Object System.Collections.Generic.List[object]
  $script:trees = 0
  $script:allowReserve = $false
  $script:nearest = 999.0
  $script:nearestWhat = ''
  # Pad, the ready route along y=-10, and the leg north to (30, 20).
  # A gap at x=25..29 is left for the first solid obstacle.
  Add-Keep -24 -24 24 24
  Add-Keep -55 -18 24.6 -2
  Add-Keep 29.4 -18 48 30
  Add-Keep 22 -2 42 30
}

function Add-Keep([double]$x0, [double]$y0, [double]$x1, [double]$y1) {
  if ($x0 -gt $x1) { $t = $x0; $x0 = $x1; $x1 = $t }
  if ($y0 -gt $y1) { $t = $y0; $y0 = $y1; $y1 = $t }
  [void]$script:keep.Add([pscustomobject]@{x0=$x0; y0=$y0; x1=$x1; y1=$y1})
}

function Free([double]$x0, [double]$y0, [double]$x1, [double]$y1) {
  if ($x0 -gt $x1) { $t = $x0; $x0 = $x1; $x1 = $t }
  if ($y0 -gt $y1) { $t = $y0; $y0 = $y1; $y1 = $t }
  if ($x0 -lt -246 -or $y0 -lt -246 -or $x1 -gt 246 -or $y1 -gt 246) { return $false }
  $ki = 0
  foreach ($k in $script:keep) {
    if ($script:allowReserve -and $ki -gt 0) { $ki++; continue }
    $ki++
    if ($x1 -gt $k.x0 -and $x0 -lt $k.x1 -and $y1 -gt $k.y0 -and $y0 -lt $k.y1) { return $false }
  }
  foreach ($f in $script:foot) {
    if ($x1 -gt ($f.x0 - 0.4) -and $x0 -lt ($f.x1 + 0.4) -and $y1 -gt ($f.y0 - 0.4) -and $y0 -lt ($f.y1 + 0.4)) { return $false }
  }
  return $true
}

function Remember([double]$x0, [double]$y0, [double]$x1, [double]$y1, [string]$what) {
  if ($x0 -gt $x1) { $t = $x0; $x0 = $x1; $x1 = $t }
  if ($y0 -gt $y1) { $t = $y0; $y0 = $y1; $y1 = $t }
  [void]$script:foot.Add([pscustomobject]@{x0=$x0; y0=$y0; x1=$x1; y1=$y1})
  $dx = 0.0
  if (0 -lt $x0) { $dx = $x0 } elseif (0 -gt $x1) { $dx = -$x1 }
  $dy = 0.0
  if (0 -lt $y0) { $dy = $y0 } elseif (0 -gt $y1) { $dy = -$y1 }
  $d = [math]::Sqrt($dx * $dx + $dy * $dy)
  if ($d -lt $script:nearest) { $script:nearest = $d; $script:nearestWhat = $what }
}

function GroundZ([double]$x, [double]$y) {
  if ($null -eq $script:ground) { return 0.0 }
  return [double](& $script:ground $x $y)
}

function New-Lat([int]$n, [int]$seed) {
  $rng = [Random]::new($seed)
  $a = New-Object 'double[,]' $n, $n
  for ($j = 0; $j -lt $n; $j++) {
    for ($i = 0; $i -lt $n; $i++) { $a[$i, $j] = $rng.NextDouble() }
  }
  return ,$a
}

function Sample-Lat($a, [double]$u, [double]$v) {
  $n = $a.GetLength(0)
  if ($u -lt 0) { $u = 0 } elseif ($u -gt 0.9999) { $u = 0.9999 }
  if ($v -lt 0) { $v = 0 } elseif ($v -gt 0.9999) { $v = 0.9999 }
  $x = $u * ($n - 1)
  $y = $v * ($n - 1)
  $i = [int][math]::Floor($x)
  $j = [int][math]::Floor($y)
  if ($i -ge ($n - 1)) { $i = $n - 2 }
  if ($j -ge ($n - 1)) { $j = $n - 2 }
  $tx = $x - $i
  $ty = $y - $j
  $tx = $tx * $tx * (3.0 - 2.0 * $tx)
  $ty = $ty * $ty * (3.0 - 2.0 * $ty)
  $n00 = $a[$i, $j]
  $n10 = $a[($i + 1), $j]
  $n01 = $a[$i, ($j + 1)]
  $n11 = $a[($i + 1), ($j + 1)]
  return $n00 * (1 - $tx) * (1 - $ty) + $n10 * $tx * (1 - $ty) + $n01 * (1 - $tx) * $ty + $n11 * $tx * $ty
}

function Flatten([double]$x, [double]$y, [double]$h) {
  $d = [math]::Max([math]::Abs($x), [math]::Abs($y))
  if ($d -lt 22) { return 0.0 }
  if ($d -lt 46) {
    $t = ($d - 22) / 24.0
    $s = $t * $t * (3.0 - 2.0 * $t)
    $h = $h * $s
  }
  $dx = ($x - 27.2) / 1.7
  $dy = ($y + 10.0) / 6.5
  $h += 6.2 * [math]::Exp(-($dx * $dx + $dy * $dy))
  if ($d -lt 21.5) { return 0.0 }
  return $h
}

function Add-Visual([double]$x, [double]$y, [double]$z, [double]$sx, [double]$sy, [double]$sz, [double]$r, [double]$g, [double]$b, [double]$yaw) {
  [void]$script:visual.Add([pscustomobject]@{x=$x;y=$y;z=$z;sx=$sx;sy=$sy;sz=$sz;r=$r;g=$g;b=$b;yaw=$yaw;kind='box'})
}

function Add-Cone([double]$x, [double]$y, [double]$z, [double]$rad, [double]$h, [double]$r, [double]$g, [double]$b) {
  [void]$script:visual.Add([pscustomobject]@{x=$x;y=$y;z=$z;sx=$rad;sy=$h;sz=0;r=$r;g=$g;b=$b;yaw=0;kind='cone'})
}

function Add-Phys([double]$x, [double]$y, [double]$z, [double]$sx, [double]$sy, [double]$sz, [double]$r, [double]$g, [double]$b) {
  [void]$script:phys.Add([pscustomobject]@{x=$x;y=$y;z=$z;sx=$sx;sy=$sy;sz=$sz;r=$r;g=$g;b=$b})
}

function Add-Wall([double]$x, [double]$y, [double]$sx, [double]$sy, [double]$sz, [double]$r, [double]$g, [double]$b, [string]$what) {
  $x0 = $x - $sx / 2; $x1 = $x + $sx / 2; $y0 = $y - $sy / 2; $y1 = $y + $sy / 2
  if (-not (Free $x0 $y0 $x1 $y1)) { return $false }
  Remember $x0 $y0 $x1 $y1 $what
  $gz = GroundZ $x $y
  Add-Phys $x $y ($gz + $sz / 2) $sx $sy $sz $r $g $b
  return $true
}

function Add-Gate([double]$height, [double]$r, [double]$g, [double]$b) {
  if (-not (Free 26.1 -18.2 28.5 -2.3)) { throw 'east gate did not fit' }
  Remember 26.1 -18.2 28.5 -2.3 'east gate'
  $gz = GroundZ 27.2 -10
  Add-Phys 27.2 -10.2 ($gz + $height / 2) 1.8 13.2 $height $r $g $b
  Add-Phys 27.2 -16.6 ($gz + ($height + 1.8) / 2) 2.4 2.4 ($height + 1.8) (0.85 * $r) (0.85 * $g) (0.85 * $b)
  Add-Phys 27.2 -3.6 ($gz + ($height + 1.8) / 2) 2.4 2.4 ($height + 1.8) (0.85 * $r) (0.85 * $g) (0.85 * $b)
}

function Place-Tree([double]$x, [double]$y, [double]$scale) {
  if ($script:trees -ge 200) { return $false }
  $gz = GroundZ $x $y
  if ($gz -lt -0.15 -or $gz -gt 34) { return $false }
  $trunk = 4.2 + 3.4 * $scale
  $crown = 3.6 + 2.4 * $scale
  $rad = 1.8 + 1.5 * $scale
  if (-not (Free ($x - 2.2) ($y - 2.2) ($x + 2.2) ($y + 2.2))) { return $false }
  Remember ($x - 0.35) ($y - 0.35) ($x + 0.35) ($y + 0.35) 'tree'
  Add-Phys $x $y ($gz + $trunk / 2) 0.42 0.42 $trunk (0.28 + 0.08 * (Unit)) (0.18 + 0.04 * (Unit)) 0.10
  $g1 = 0.22 + 0.16 * (Unit)
  Add-Cone $x $y ($gz + $trunk + $crown * 0.35) $rad $crown (0.10 + 0.06 * (Unit)) $g1 (0.08 + 0.04 * (Unit))
  Add-Cone ($x + 0.4) ($y - 0.3) ($gz + $trunk + $crown * 0.55) ($rad * 0.72) ($crown * 0.7) (0.12) ($g1 + 0.05) 0.09
  $script:trees++
  return $true
}

function Place-Grove([double]$x0, [double]$y0, [double]$x1, [double]$y1, [double]$step, [int]$limit) {
  $n0 = $script:trees
  $y = $y0
  while ($y -lt $y1) {
    if (($script:trees - $n0) -ge $limit) { return }
    $x = $x0 + (Unit) * $step * 0.5
    while ($x -lt $x1) {
      if (($script:trees - $n0) -ge $limit) { return }
      if ((Unit) -gt 0.38) {
        [void](Place-Tree ($x + (Unit) * 2.5 - 1.2) ($y + (Unit) * 2.5 - 1.2) (Unit))
      }
      $x += $step
    }
    $y += $step * (0.85 + 0.3 * (Unit))
  }
}

function Place-Building([double]$x, [double]$y, [double]$w, [double]$d, [int]$floors, [double]$floorH, [string]$wall, [string]$roofType, [string]$roofShape, [double]$roofH, [double]$yaw) {
  if ($floors -lt 1) { $floors = 1 }
  if ($w -lt 8 -or $d -lt 8) { return $false }
  $rad = $yaw * [math]::PI / 180.0
  $c = [math]::Abs([math]::Cos($rad))
  $s = [math]::Abs([math]::Sin($rad))
  $hw = 0.5 * ($w * $c + $d * $s)
  $hd = 0.5 * ($w * $s + $d * $c)
  $x0 = $x - $hw; $x1 = $x + $hw; $y0 = $y - $hd; $y1 = $y + $hd
  if (-not (Free $x0 $y0 $x1 $y1)) { return $false }
  $z = GroundZ $x $y
  $z1 = GroundZ $x0 $y0
  $z2 = GroundZ $x1 $y1
  if ([math]::Abs($z - $z1) -gt 1.6 -or [math]::Abs($z - $z2) -gt 1.6) { return $false }
  if ($z -lt -0.25 -or $z -gt 4.5) { return $false }
  Remember $x0 $y0 $x1 $y1 'building'
  [void]$script:built.Add([pscustomobject]@{
    x=$x; y=$y; z=$z; w=$w; d=$d; floors=$floors; floorH=$floorH
    wall=$wall; roofType=$roofType; roofShape=$roofShape; roofH=$roofH; yaw=$yaw
  })
  return $true
}

function Floors-City([double]$x, [double]$y) {
  $dx = $x - 120; $dy = $y - 70
  $dist = [math]::Sqrt($dx * $dx + $dy * $dy)
  if ($dist -lt 80) { return 2 }
  if ($dist -lt 140) { return (2 + (Pick 0 2)) }
  if ($dist -lt 200) { return (3 + (Pick 0 4)) }
  return (5 + (Pick 0 5))
}

function Wall-For([int]$floors) {
  if ($floors -le 2) {
    return @('residential building','old brick building','brick building','orange building','classic building','old house')[(Pick 0 6)]
  }
  if ($floors -le 5) {
    return @('office building','windowed building','concrete building','old office building','classic building')[(Pick 0 5)]
  }
  return @('glass highrise','blue glass building','highrise','office building','transparent highrise')[(Pick 0 5)]
}

function Roof-For([int]$floors) {
  if ($floors -le 2) {
    $shape = @('hipped roof','gabled roof','pyramidal roof')[(Pick 0 3)]
    $type = @('tiled','old tiles','slate')[(Pick 0 3)]
    return @($type, $shape, (2.2 + (Unit) * 1.6))
  }
  $type = @('bitumen','gravel','sheet metal')[(Pick 0 3)]
  return @($type, 'flat roof', 1.4)
}

function Header([string]$title, [string]$blurb, [bool]$grass, [bool]$asphalt, [bool]$building) {
  L '#VRML_SIM R2025a utf8'
  L ''
  L 'EXTERNPROTO "../projects/robots/dji/mavic/protos/Mavic2Pro.proto"'
  L 'EXTERNPROTO "../projects/objects/backgrounds/protos/TexturedBackground.proto"'
  L 'EXTERNPROTO "../projects/objects/backgrounds/protos/TexturedBackgroundLight.proto"'
  if ($grass) { L 'EXTERNPROTO "../projects/appearances/protos/Grass.proto"' }
  if ($asphalt) { L 'EXTERNPROTO "../projects/appearances/protos/Asphalt.proto"' }
  if ($building) { L 'EXTERNPROTO "../projects/objects/buildings/protos/SimpleBuilding.proto"' }
  L ''
  L 'WorldInfo {'
  L '  info ['
  L '    "500 x 500 m. Flat takeoff square about 44 m at the origin."'
  L '    "The ready route goes east along y=-10 and meets one solid obstacle just outside the pad."'
  L ('    "{0}"' -f $blurb)
  L '  ]'
  L ('  title "{0}"' -f $title)
  L '  basicTimeStep 8'
  L '  defaultDamping Damping {'
  L '    linear 0.5'
  L '    angular 0.5'
  L '  }'
  L '}'
  L 'Viewpoint {'
  L '  orientation -0.11914522061843065 0 0.9928768384869221 2.7'
  L '  position 120.0 -58.0 70.0'
  L '  near 0.5'
  L '  far 4000'
  L '  follow "Mavic 2 PRO"'
  L '  followSmoothness 0.25'
  L '}'
  L 'TexturedBackground {'
  L '}'
  L 'TexturedBackgroundLight {'
  L '}'
}

function Emit-Flat([bool]$grass, [double]$r, [double]$g, [double]$b) {
  L 'Solid {'
  L '  translation 0 0 -0.2'
  L '  name "ground"'
  L '  children ['
  L '    Shape {'
  if ($grass) {
    L '      appearance Grass {'
    L '        type "mossy"'
    L '        textureTransform TextureTransform { scale 80 80 }'
    L '      }'
  } else {
    L '      appearance PBRAppearance {'
    L ('        baseColor {0:F2} {1:F2} {2:F2}' -f $r, $g, $b)
    L '        metalness 0'
    L '        roughness 1'
    L '      }'
  }
  L '      geometry Box { size 500 500 0.4 }'
  L '    }'
  L '  ]'
  L '  boundingObject Box { size 500 500 0.4 }'
  L '}'
}

function Emit-Terrain([double]$r, [double]$g, [double]$b, [bool]$grass) {
  $dim = 161
  $step = 500.0 / 160.0
  $heights = New-Object System.Collections.Generic.List[string]
  for ($iy = 0; $iy -lt $dim; $iy++) {
    $row = New-Object System.Collections.Generic.List[string]
    $wy = -250.0 + $iy * $step
    for ($ix = 0; $ix -lt $dim; $ix++) {
      $wx = -250.0 + $ix * $step
      $h = GroundZ $wx $wy
      [void]$row.Add(('{0:F2}' -f $h))
    }
    [void]$heights.Add(($row -join ' '))
  }
  L 'Solid {'
  L '  translation -250 -250 0'
  L '  name "ground"'
  L '  children ['
  L '    Shape {'
  if ($grass) {
    L '      appearance Grass {'
    L '        type "mossy"'
    L '        textureTransform TextureTransform { scale 60 60 }'
    L '      }'
  } else {
    L '      appearance PBRAppearance {'
    L ('        baseColor {0:F2} {1:F2} {2:F2}' -f $r, $g, $b)
    L '        metalness 0'
    L '        roughness 1'
    L '      }'
  }
  L '      geometry DEF GROUND ElevationGrid {'
  L ('        xDimension {0}' -f $dim)
  L ('        xSpacing {0:F4}' -f $step)
  L ('        yDimension {0}' -f $dim)
  L ('        ySpacing {0:F4}' -f $step)
  L '        thickness 6'
  L '        height ['
  foreach ($line in $heights) { L ('          {0}' -f $line) }
  L '        ]'
  L '      }'
  L '    }'
  L '  ]'
  L '  boundingObject USE GROUND'
  L '}'
}

function Emit-Pad {
  Add-Visual 0 0 0.025 52 52 0.02 0.62 0.62 0.58 0
  Add-Visual 0 0 0.045 44 44 0.02 0.45 0.45 0.43 0
}

function Emit-Lists {
  if ($script:visual.Count -gt 0) {
    L 'Solid {'
    L '  name "dressing"'
    L '  children ['
    foreach ($v in $script:visual) {
      L '    Pose {'
      L ('      translation {0:F2} {1:F2} {2:F2}' -f $v.x, $v.y, $v.z)
      if ($v.kind -ne 'cone' -and [math]::Abs($v.yaw) -gt 0.01) {
        L ('      rotation 0 0 1 {0:F4}' -f $v.yaw)
      }
      L '      children ['
      L '        Shape {'
      L '          castShadows FALSE'
      L '          appearance PBRAppearance {'
      L ('            baseColor {0:F2} {1:F2} {2:F2}' -f $v.r, $v.g, $v.b)
      L '            metalness 0'
      L '            roughness 1'
      L '          }'
      if ($v.kind -eq 'cone') {
        L ('          geometry Cone {{ bottomRadius {0:F2} height {1:F2} }}' -f $v.sx, $v.sy)
      } else {
        L ('          geometry Box {{ size {0:F2} {1:F2} {2:F2} }}' -f $v.sx, $v.sy, $v.sz)
      }
      L '        }'
      L '      ]'
      L '    }'
    }
    L '  ]'
    L '}'
  }
  if ($script:phys.Count -gt 0) {
    L 'Solid {'
    L '  name "solids"'
    L '  children ['
    foreach ($p in $script:phys) {
      L '    Pose {'
      L ('      translation {0:F2} {1:F2} {2:F2}' -f $p.x, $p.y, $p.z)
      L '      children ['
      L '        Shape {'
      L '          appearance PBRAppearance {'
      L ('            baseColor {0:F2} {1:F2} {2:F2}' -f $p.r, $p.g, $p.b)
      L '            metalness 0'
      L '            roughness 1'
      L '          }'
      L ('          geometry Box {{ size {0:F2} {1:F2} {2:F2} }}' -f $p.sx, $p.sy, $p.sz)
      L '        }'
      L '      ]'
      L '    }'
    }
    L '  ]'
    L '  boundingObject Group {'
    L '    children ['
    foreach ($p in $script:phys) {
      L '      Transform {'
      L ('        translation {0:F2} {1:F2} {2:F2}' -f $p.x, $p.y, $p.z)
      L '        children ['
      L ('          Box {{ size {0:F2} {1:F2} {2:F2} }}' -f $p.sx, $p.sy, $p.sz)
      L '        ]'
      L '      }'
    }
    L '    ]'
    L '  }'
    L '}'
  }
  $i = 1
  foreach ($bd in $script:built) {
    $nm = 'b{0:D3}' -f $i
    $i++
    L 'SimpleBuilding {'
    L ('  translation {0:F2} {1:F2} {2:F2}' -f $bd.x, $bd.y, $bd.z)
    if ([math]::Abs($bd.yaw) -gt 0.1) {
      L ('  rotation 0 0 1 {0:F4}' -f ($bd.yaw * [math]::PI / 180.0))
    }
    L ('  name "{0}"' -f $nm)
    L ('  floorHeight {0:F2}' -f $bd.floorH)
    L ('  floorNumber {0}' -f $bd.floors)
    L '  corners ['
    L ('    {0:F2} {1:F2}' -f ($bd.w / 2), ($bd.d / 2))
    L ('    {0:F2} {1:F2}' -f ($bd.w / 2), (-$bd.d / 2))
    L ('    {0:F2} {1:F2}' -f (-$bd.w / 2), (-$bd.d / 2))
    L ('    {0:F2} {1:F2}' -f (-$bd.w / 2), ($bd.d / 2))
    L '  ]'
    L ('  wallType "{0}"' -f $bd.wall)
    L ('  roofType "{0}"' -f $bd.roofType)
    L ('  roofShape "{0}"' -f $bd.roofShape)
    L ('  roofHeight {0:F2}' -f $bd.roofH)
    L '  enableBoundingObject TRUE'
    L '}'
  }
  L $Robot
}

function Save-World([string]$name) {
  $path = Join-Path $WorldDir $name
  $text = $script:b.ToString()
  $utf8 = New-Object System.Text.UTF8Encoding $false
  [IO.File]::WriteAllText($path, $text, $utf8)
  $near = '{0:F1}' -f $script:nearest
  Write-Output ('{0}  buildings={1}  trees={2}  solids={3}  nearest={4} m ({5})' -f $name, $script:built.Count, $script:trees, $script:phys.Count, $near, $script:nearestWhat)
}

function Add-RoadCross {
  Add-Visual 0 -10 0.02 160 7 0.02 0.32 0.32 0.31 0
  Add-Visual 30 8 0.02 7 70 0.02 0.32 0.32 0.31 0
  Add-Visual 0 0 0.02 7 90 0.02 0.32 0.32 0.31 0
}

function Map-Polygon {
  Reset-Scene 11
  Header 'Полигон 500 м' 'Obstacle course: walls of 5, 8, 14 and 22 m stand on the east road.' $true $true $true
  Emit-Flat $true 0 0 0
  Emit-Pad
  Add-RoadCross
  Add-Gate 5.2 0.55 0.50 0.46
  [void](Add-Wall 78 0 2.2 26 8 0.50 0.47 0.42 'wall 8 m')
  [void](Add-Wall 128 6 2.2 20 14 0.46 0.44 0.40 'wall 14 m')
  [void](Add-Wall 186 -4 2.4 24 22 0.40 0.38 0.36 'wall 22 m')
  [void](Place-Building -78 62 32 18 2 4.2 'concrete building' 'bitumen' 'flat roof' 1.2 0)
  [void](Place-Building -78 96 18 12 1 3.2 'factory building' 'sheet metal' 'gabled roof' 3.0 0)
  $y = -48
  $x = -70
  for ($n = 0; $n -lt 7; $n++) {
    [void](Add-Wall $x $y 8 1.6 2.6 0.62 0.48 0.28 'slalom')
    $x += 18
    $y = -48 - (($n % 2) * 14) + 7
  }
  [void](Place-Building 150 70 22 16 3 3.2 'windowed building' 'bitumen' 'flat roof' 1.2 0)
  Place-Grove 40 36 120 110 10 28
  Place-Grove 60 40 210 210 12 40
  Place-Grove -220 -220 -40 -70 12 36
  for ($k = 0; $k -lt 14; $k++) {
    Add-Visual (-90 + $k * 14) 0 0.08 0.8 0.15 0.04 0.85 0.75 0.20 0
  }
  Emit-Lists
  Save-World 'mavic_arena.wbt'
}

function Map-Hills {
  Reset-Scene 22
  $script:latA = New-Lat 16 2201
  $script:latB = New-Lat 34 2202
  $script:ground = {
    param($x, $y)
    $u = ($x + 250.0) / 500.0
    $v = ($y + 250.0) / 500.0
    $n = Sample-Lat $script:latA $u $v
    $f = Sample-Lat $script:latB $u $v
    $h = 3.0 + 16.0 * $n + 5.0 * $f
    $h += 12.0 * [math]::Exp(-($x - 150) * ($x - 150) / 9000.0)
    return (Flatten $x $y $h)
  }
  Header 'Холмы и лес 500 м' 'Clumped woods, a ridge to the east, and a mound on the ready route.' $true $true $false
  Emit-Terrain 0.45 0.52 0.28 $true
  Emit-Pad
  Add-RoadCross
  Place-Grove 40 -30 110 40 10 22
  Place-Grove 50 40 220 220 10 40
  Place-Grove -230 -230 -40 -40 10 40
  Place-Grove 90 -220 190 -30 14 24
  Place-Grove -200 50 -50 220 12 30
  for ($k = 0; $k -lt 18; $k++) {
    $x = -180 + (Unit) * 360
    $y = -180 + (Unit) * 360
    $gz = GroundZ $x $y
    if ($gz -gt 6 -and $gz -lt 22 -and (Free ($x - 2) ($y - 2) ($x + 2) ($y + 2))) {
      $s = 1.6 + (Unit) * 2.2
      Remember ($x - $s) ($y - $s) ($x + $s) ($y + $s) 'boulder'
      Add-Phys $x $y ($gz + $s * 0.35) ($s * 1.6) ($s * 1.2) ($s * 0.9) 0.45 0.42 0.38
    }
  }
  Emit-Lists
  Save-World 'mavic_terrain.wbt'
}

function Map-City {
  Reset-Scene 33
  Header 'Город 500 м' 'Blocks and courtyards around a cross of avenues. One tower in the north-east is above 80 m.' $false $true $true
  Emit-Flat $false 0.34 0.35 0.33
  Emit-Pad
  Add-RoadCross
  Add-Gate 5.2 0.55 0.50 0.46
  Add-Keep 78 -130 148 -58
  $xs = @(-236,-176,-118,-62,-30,30,78,132,188,240)
  $ys = @(-236,-172,-112,-58,-30,30,86,142,196,240)
  for ($i = 0; $i -lt ($xs.Count - 1); $i++) {
    for ($j = 0; $j -lt ($ys.Count - 1); $j++) {
      $x0 = $xs[$i] + 4.5
      $x1 = $xs[$i + 1] - 4.5
      $y0 = $ys[$j] + 4.5
      $y1 = $ys[$j + 1] - 4.5
      $cw = $x1 - $x0
      $ch = $y1 - $y0
      if ($cw -lt 16 -or $ch -lt 16) { continue }
      $cx = ($x0 + $x1) / 2
      $cy = ($y0 + $y1) / 2
      $made = $false
      if ($cw -gt 46 -and $ch -gt 46 -and (Unit) -gt 0.55) {
        $depth = 11 + (Unit) * 3
        $spanW = $cw - 2 * $depth
        $spanH = $ch - 2 * $depth
        if ($spanW -gt 12 -and $spanH -gt 12) {
          $floors = Floors-City $cx $cy
          $wall = Wall-For $floors
          $roof = Roof-For $floors
          $a = Place-Building $cx ($y0 + $depth / 2) $spanW $depth $floors 3.0 $wall $roof[0] $roof[1] $roof[2] 0
          $floors = Floors-City $cx $cy
          $wall = Wall-For $floors
          $roof = Roof-For $floors
          $b = Place-Building $cx ($y1 - $depth / 2) $spanW $depth $floors 3.0 $wall $roof[0] $roof[1] $roof[2] 0
          $floors = Floors-City $cx $cy
          $wall = Wall-For $floors
          $roof = Roof-For $floors
          $c = Place-Building ($x0 + $depth / 2) $cy $depth ($spanH * 0.8) $floors 3.0 $wall $roof[0] $roof[1] $roof[2] 0
          $floors = Floors-City $cx $cy
          $wall = Wall-For $floors
          $roof = Roof-For $floors
          $d = Place-Building ($x1 - $depth / 2) $cy $depth ($spanH * 0.8) $floors 3.0 $wall $roof[0] $roof[1] $roof[2] 0
          if ($a -or $b -or $c -or $d) {
            $made = $true
            if ((Unit) -gt 0.5) { [void](Place-Tree $cx $cy (Unit)) }
          }
        }
      }
      if (-not $made) {
        $bw = [math]::Min($cw - 1, 12 + (Unit) * 16)
        $bd = [math]::Min($ch - 1, 10 + (Unit) * 14)
        $ox = ($cw - $bw) * ((Unit) - 0.5) * 0.7
        $oy = ($ch - $bd) * ((Unit) - 0.5) * 0.7
        $floors = Floors-City ($cx + $ox) ($cy + $oy)
        $wall = Wall-For $floors
        $roof = Roof-For $floors
        [void](Place-Building ($cx + $ox) ($cy + $oy) $bw $bd $floors 3.0 $wall $roof[0] $roof[1] $roof[2] 0)
      }
    }
  }
  [void](Place-Building 205 195 28 22 26 3.15 'glass highrise' 'bitumen' 'flat roof' 1.6 0)
  Add-Visual 110 -94 0.04 56 48 0.03 0.55 0.56 0.52 0
  $script:allowReserve = $true
  Place-Grove 86 -122 140 -66 8 14
  $script:allowReserve = $false
  foreach ($sx in @(-78,-52,58,78,100)) {
    [void](Place-Tree $sx 46 0.4)
    [void](Place-Tree $sx -52 0.35)
  }
  for ($k = -2; $k -le 2; $k++) {
    Add-Visual (0) (-10 + $k * 0) 2.2 0.18 0.18 4.2 0.25 0.27 0.28 0
  }
  foreach ($lx in @(-80,-40,70,120,170)) {
    Add-Visual $lx -10 2.3 0.16 0.16 4.4 0.22 0.24 0.26 0
    Add-Visual 30 $lx 2.3 0.16 0.16 4.4 0.22 0.24 0.26 0
  }
  Emit-Lists
  Save-World 'mavic_city.wbt'
}

function Map-Shore {
  Reset-Scene 44
  Header 'Набережная 500 м' 'The water sits south of a curved promenade. Houses follow the shore; the north is a park.' $true $true $true
  Emit-Flat $true 0 0 0
  Emit-Pad
  Add-RoadCross
  Add-Gate 5.2 0.55 0.50 0.46
  for ($i = -6; $i -le 6; $i++) {
    $x = $i * 42.0
    $shore = -62 + 14 * [math]::Sin($x / 80.0)
    $mid = ($shore + (-250)) / 2
    $len = $shore - (-250)
    Add-Visual $x $mid -0.08 48 $len 0.12 0.12 0.34 0.46 0
    Add-Visual $x ($shore + 5) 0.03 40 8 0.03 0.68 0.64 0.56 0
  }
  [void](Add-Wall 10 -78 6 28 0.5 0.62 0.58 0.50 'pier')
  Add-Visual 10 -78 1.1 0.25 28 0.08 0.75 0.75 0.72 0
  $spots = @(
    @{x=-90; y=-28}, @{x=-55; y=-24}, @{x=-20; y=-36},
    @{x=55; y=-30}, @{x=95; y=-22}, @{x=140; y=-34}, @{x=185; y=-26},
    @{x=-140; y=-20}, @{x=-170; y=20}, @{x=160; y=10}, @{x=200; y=40}
  )
  foreach ($s in $spots) {
    $floors = 2 + (Pick 0 2)
    $roof = Roof-For 2
    [void](Place-Building $s.x $s.y (12 + (Unit) * 8) (10 + (Unit) * 6) $floors 3.1 (Wall-For 2) $roof[0] $roof[1] $roof[2] 0)
  }
  [void](Place-Building -120 40 16 14 4 3.2 'classic building' 'slate' 'hipped roof' 3.2 0)
  [void](Place-Building 70 55 22 14 3 3.2 'windowed building' 'bitumen' 'flat roof' 1.3 0)
  [void](Place-Building 120 90 14 12 2 3.2 'orange building' 'tiled' 'gabled roof' 2.8 0)
  foreach ($tx in @(-150,-100,-40,40,90,150,200)) {
    $shore = -62 + 14 * [math]::Sin($tx / 80.0)
    [void](Place-Tree $tx ($shore + 11) (0.3 + (Unit) * 0.4))
  }
  Place-Grove -40 70 230 230 11 36
  Place-Grove -230 80 -80 220 12 28
  Emit-Lists
  Save-World 'mavic_shore.wbt'
}

function Map-River {
  Reset-Scene 55
  $script:latA = New-Lat 14 5501
  $script:ground = {
    param($x, $y)
    $cx = 78 + 22 * [math]::Sin($y / 95.0)
    $d = [math]::Abs($x - $cx)
    $n = Sample-Lat $script:latA (($x + 250) / 500) (($y + 250) / 500)
    if ($d -lt 14) { $h = -1.6 }
    elseif ($d -lt 26) {
      $t = ($d - 14) / 12.0
      $h = -1.6 + $t * (2.2 + 1.4 * $n)
    } else { $h = 1.4 + 2.2 * $n }
    return (Flatten $x $y $h)
  }
  Header 'Река и мост 500 м' 'The channel bends east of the pad. The bridge deck is 8 m above the water.' $true $true $true
  Emit-Terrain 0.4 0.5 0.28 $true
  Emit-Pad
  Add-RoadCross
  for ($i = -5; $i -le 5; $i++) {
    $y = $i * 46.0
    $cx = 78 + 22 * [math]::Sin($y / 95.0)
    Add-Visual $cx $y -0.35 26 52 0.16 0.10 0.32 0.48 0
  }
  # Deck and piers are explicit: the deck must sit above the channel, not on the mound.
  Remember 52 -6 118 6 'bridge'
  Add-Phys 85 0 8.0 66 9 0.6 0.55 0.55 0.53
  Add-Phys 68 0 3.0 2.4 7.2 9.4 0.45 0.44 0.42
  Add-Phys 102 0 3.0 2.4 7.2 9.4 0.45 0.44 0.42
  Add-Visual 85 4.2 8.5 66 0.25 0.7 0.7 0.7 0.68 0
  Add-Visual 85 -4.2 8.5 66 0.25 0.7 0.7 0.7 0.68 0
  foreach ($h in @(
      @{x=42; y=40}, @{x=46; y=78}, @{x=40; y=-55}, @{x=48; y=-100},
      @{x=-70; y=60}, @{x=-90; y=-70}, @{x=150; y=40}, @{x=160; y=-40}
    )) {
    $roof = Roof-For 2
    [void](Place-Building $h.x $h.y (11 + (Unit) * 6) (9 + (Unit) * 4) (1 + (Pick 0 2)) 3.2 (Wall-For 2) $roof[0] $roof[1] $roof[2] 0)
  }
  Place-Grove 130 -200 230 200 13 36
  Place-Grove -220 30 -80 220 12 28
  Place-Grove -200 -220 -60 -40 13 24
  Emit-Lists
  Save-World 'mavic_river.wbt'
}

function Map-Village {
  Reset-Scene 66
  Header 'Посёлок 500 м' 'Hamlets with yards and hedges along a lane south of the pad, plus a chapel and two orchards.' $true $true $true
  Emit-Flat $true 0 0 0
  Emit-Pad
  Add-RoadCross
  [void](Add-Wall 27.2 -10 1.6 12 2.4 0.20 0.38 0.16 'hedge gate')
  $hamlets = @(
    @{x=-80; y=55}, @{x=-140; y=-80}, @{x=80; y=70}, @{x=145; y=-75},
    @{x=-160; y=140}, @{x=180; y=110}, @{x=-40; y=-110}, @{x=40; y=150},
    @{x=200; y=-160}, @{x=-200; y=-20}
  )
  foreach ($h in $hamlets) {
    $hx = $h.x; $hy = $h.y
    foreach ($side in @(
        @{x=0; y=-16; yaw=0}, @{x=0; y=16; yaw=180}, @{x=-16; y=0; yaw=90}, @{x=16; y=0; yaw=270}
      )) {
      $roof = Roof-For 2
      [void](Place-Building ($hx + $side.x) ($hy + $side.y) (10 + (Unit) * 4) (8 + (Unit) * 3) (1 + (Pick 0 2)) 3.0 (Wall-For 2) $roof[0] $roof[1] $roof[2] $side.yaw)
    }
    [void](Add-Wall $hx ($hy - 11) 22 0.6 2.2 0.18 0.36 0.14 'yard')
    [void](Add-Wall $hx ($hy + 11) 14 0.6 2.2 0.18 0.36 0.14 'yard')
    [void](Add-Wall ($hx - 11) $hy 0.6 16 2.2 0.18 0.36 0.14 'yard')
    [void](Add-Wall ($hx + 11) $hy 0.6 16 2.2 0.18 0.36 0.14 'yard')
  }
  [void](Place-Building 168 -130 12 10 1 4.5 'old house' 'old tiles' 'pyramidal roof' 7.5 0)
  Place-Grove -120 90 -40 180 8 28
  Place-Grove 70 -180 150 -110 8 24
  Add-Visual -40 -110 0.02 70 5 0.02 0.45 0.38 0.26 0.4
  Add-Visual 80 70 0.02 5 80 0.02 0.45 0.38 0.26 1.2
  Emit-Lists
  Save-World 'mavic_village.wbt'
}

function Map-Port {
  Reset-Scene 77
  Header 'Порт 500 м' 'Quay and water to the east, warehouses, and container stacks with aisles.' $false $true $true
  Emit-Flat $false 0.38 0.39 0.37
  Emit-Pad
  Add-RoadCross
  Add-Gate 5.2 0.55 0.50 0.46
  Add-Visual 210 0 -0.05 80 500 0.1 0.11 0.30 0.42 0
  [void](Add-Wall 172 40 1.6 280 1.8 0.48 0.48 0.46 'quay')
  [void](Place-Building 128 -70 46 18 2 4.5 'factory building' 'sheet metal' 'gabled roof' 2.4 0)
  [void](Place-Building 128 10 38 16 2 5.0 'concrete building' 'bitumen' 'flat roof' 1.2 0)
  [void](Place-Building 124 78 52 20 1 6.0 'factory building' 'sheet metal' 'flat roof' 1.0 0)
  $colors = @(
    @(0.70,0.18,0.16), @(0.15,0.32,0.62), @(0.20,0.42,0.28), @(0.55,0.48,0.22), @(0.72,0.72,0.70)
  )
  for ($row = 0; $row -lt 6; $row++) {
    if ($row -eq 2 -or $row -eq 4) { continue }
    $x = 52 + $row * 8
    for ($k = 0; $k -lt 10; $k++) {
      $y = 36 + $k * 8
      $stack = 1 + (($row + $k) % 3)
      if (-not (Free ($x - 3.1) ($y - 1.3) ($x + 3.1) ($y + 1.3))) { continue }
      Remember ($x - 3.1) ($y - 1.3) ($x + 3.1) ($y + 1.3) 'container'
      $gz = GroundZ $x $y
      for ($s = 0; $s -lt $stack; $s++) {
        $col = $colors[($row + $k + $s) % 5]
        Add-Phys $x $y ($gz + 2.55 * ($s + 0.5)) 6.05 2.4 2.55 $col[0] $col[1] $col[2]
      }
    }
  }
  foreach ($cy in @(-80,-20,50,120)) {
    Add-Phys 176 $cy 16 1.4 1.4 32 0.72 0.55 0.18
    Add-Visual 166 $cy 31 22 1.1 1.1 0.75 0.58 0.20 0
    Remember 168 ($cy - 2) 184 ($cy + 2) 'crane'
  }
  Place-Grove -200 -80 -60 200 14 30
  Emit-Lists
  Save-World 'mavic_port.wbt'
}

function Map-Canyon {
  Reset-Scene 88
  $script:latA = New-Lat 18 8801
  $script:ground = {
    param($x, $y)
    $axis = 18 * [math]::Sin($y / 80.0)
    $dist = $x - $axis
    $wall = [math]::Min(1.0, [math]::Abs($dist) / 38.0)
    $n = Sample-Lat $script:latA (($x + 250) / 500) (($y + 250) / 500)
    $h = 1.2 + 46.0 * $wall * $wall + 4.0 * $n * $wall
    return (Flatten $x $y $h)
  }
  Header 'Ущелье 500 м' 'A winding valley between ridges. Rock pillars stand on the valley floor.' $false $true $false
  Emit-Terrain 0.48 0.40 0.32 $false
  Emit-Pad
  Add-RoadCross
  for ($k = 0; $k -lt 14; $k++) {
    $y = -180 + $k * 28 + (Unit) * 8
    $axis = 18 * [math]::Sin($y / 80.0)
    $x = $axis + ((Unit) - 0.5) * 18
    $gz = GroundZ $x $y
    if ($gz -gt 0.3 -and $gz -lt 8) {
      $h = 8 + (Unit) * 16
      $w = 3 + (Unit) * 3
      [void](Add-Wall $x $y $w $w $h 0.42 0.36 0.30 'pillar')
    }
  }
  Place-Grove -40 -20 30 20 12 8
  Place-Grove 36 55 90 210 15 16
  Place-Grove -230 80 -80 230 16 22
  Place-Grove 120 -200 230 40 16 18
  Emit-Lists
  Save-World 'mavic_canyon.wbt'
}

function Map-Fields {
  Reset-Scene 99
  Header 'Поля 500 м' 'Irregular plots, hedge lines with gates, a farm, and a tree belt along the track.' $true $true $true
  Emit-Flat $true 0 0 0
  Emit-Pad
  Add-RoadCross
  [void](Add-Wall 27.2 -10 1.4 12 2.4 0.18 0.36 0.14 'hedge gate')
  [void](Place-Building 86 62 14 10 2 3.1 'old house' 'old tiles' 'gabled roof' 3.4 0)
  [void](Place-Building 108 66 22 12 1 5.2 'factory building' 'sheet metal' 'gabled roof' 3.0 90)
  [void](Add-Wall 96 48 28 0.7 2.2 0.18 0.36 0.14 'farm hedge')
  [void](Add-Wall 78 62 0.7 20 2.2 0.18 0.36 0.14 'farm hedge')
  $colors = @(
    @(0.55,0.62,0.22), @(0.72,0.68,0.28), @(0.36,0.50,0.22), @(0.62,0.58,0.32), @(0.42,0.55,0.28)
  )
  $y = -230
  $row = 0
  while ($y -lt 220) {
    $ch = 32 + (Unit) * 28
    $x = -230
    $col = 0
    while ($x -lt 220) {
      $cw = 30 + (Unit) * 34
      $colr = $colors[($row + $col) % 5]
      $cx = $x + $cw / 2
      $cy = $y + $ch / 2
      if (Free ($x + 1) ($y + 1) ($x + $cw - 1) ($y + $ch - 1)) {
        Add-Visual $cx $cy 0.015 ($cw - 1.2) ($ch - 1.2) 0.02 $colr[0] $colr[1] $colr[2] 0
      }
      if ($cw -gt 16) {
        [void](Add-Wall ($x + $cw * 0.30) ($y + $ch) ($cw * 0.55) 0.7 2.3 0.16 0.34 0.12 'hedge')
      }
      if ($ch -gt 16 -and ($col % 2 -eq 0)) {
        [void](Add-Wall ($x + $cw) ($y + $ch * 0.35) 0.7 ($ch * 0.5) 2.3 0.16 0.34 0.12 'hedge')
      }
      $x += $cw
      $col++
    }
    $y += $ch
    $row++
  }
  Place-Grove 40 20 70 120 8 18
  Place-Grove -180 40 -60 70 10 16
  Emit-Lists
  Save-World 'mavic_fields.wbt'
}

function Map-Island {
  Reset-Scene 101
  $script:latA = New-Lat 15 10101
  $script:ground = {
    param($x, $y)
    $ang = [math]::Atan2($y, $x)
    $r = [math]::Sqrt($x * $x + $y * $y)
    $shore = 145 + 28 * [math]::Sin(3 * $ang) + 12 * [math]::Sin(5 * $ang + 1)
    $n = Sample-Lat $script:latA (($x + 250) / 500) (($y + 250) / 500)
    $inland = 1.0 - $r / $shore
    if ($inland -lt 0) { $h = -1.8 }
    else {
      $h = $inland * 4.5 + 0.8 * $n
      $h += 10.0 * [math]::Exp(-(($x + 30) * ($x + 30) + ($y - 80) * ($y - 80)) / 2800.0)
    }
    return (Flatten $x $y $h)
  }
  Header 'Остров 500 м' 'Irregular shore, a hill to the north, a pier to the south, and three houses on the east beach.' $true $true $true
  Emit-Terrain 0.42 0.5 0.28 $true
  Add-Visual 0 0 -0.45 520 520 0.2 0.10 0.33 0.46 0
  Emit-Pad
  Add-RoadCross
  [void](Add-Wall 0 -78 5 36 0.45 0.62 0.58 0.50 'pier')
  [void](Place-Building 62 -8 12 9 1 3.2 'old house' 'old tiles' 'gabled roof' 3.2 90)
  [void](Place-Building 70 22 11 8 2 3.0 'residential building' 'tiled' 'hipped roof' 2.6 0)
  [void](Place-Building 48 36 10 8 1 3.2 'orange building' 'tiled' 'pyramidal roof' 3.0 0)
  Place-Grove 20 -40 90 50 9 18
  Place-Grove -90 -20 -30 40 11 14
  for ($k = 0; $k -lt 16; $k++) {
    $ang = $k * 0.39
    $rad = 120 + 10 * [math]::Sin($k)
    [void](Place-Tree ([math]::Cos($ang) * $rad) ([math]::Sin($ang) * $rad) (0.2 + (Unit) * 0.5))
  }
  Emit-Lists
  Save-World 'mavic_island.wbt'
}

Map-Polygon
Map-Hills
Map-City
Map-Shore
Map-River
Map-Village
Map-Port
Map-Canyon
Map-Fields
Map-Island
