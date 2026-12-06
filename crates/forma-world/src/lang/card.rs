//! The reference card (≤ 900 tokens, measured in `tests/lang_grammar.rs` and with tiktoken
//! in `bench/world/lang/`) and the GBNF grammar for engines with constrained decoding.

/// What an agent reads to write statements.
pub const CARD: &str = r#"WORLD STATEMENTS (tool `world`; `world?` = dry run, applies nothing)
One statement per line or `;`. `#` comments. A patch applies whole or not at all.
`@r41` first = refuse if anything it touches changed after r41. `budget=N` last caps it.

make <path> : <what> [W x D x H | 40x30x20cm] [material] [static|dynamic] [key=value]
  what: table desk chair stool sofa bed shelf bookcase cabinet counter island fridge
  wardrobe nightstand lamp vase cup jar book crate rug door plant bench, wall 4m,
  slab 5m x 4m, M8, a library part, group, room 4m x 3m, like <path>
  make <path> 40x30x20cm = a box of that size
  keys: at=(x,y,z)m count=N seed=N varied mass= role= yaw=
  books/chairs or count=N: a group of N uses in a row
  make each/island : island for each rooms where stem=kitchen and area>=12m2
set <target> key=value ...        change; key~normal(740mm,15mm) stores a distribution
  keys: material mass role scale width depth height size pos x y z yaw density
  friction restitution color finish floor label kind note hour name carry
  pos+=(0.2,0,0)m x+= yaw+= add; things on it move along (carry=no: alone)
put <target> on|in|against|beside|near|under|centred|facing <path> [gap=5cm]
drop <target>                      removes it and everything below it
  set x part=chair                   replaces x in place (same name and spot)
  a selector drop or a set of >20 things replies with its dry run; then send confirm
pattern <path> around <path> count=6 [r=90cm] | along <path> count=5 [step=]
        | grid 4 x 3 [x 2] [step=50mm]          members are uses of one part
fasten <path> to <path> with 4 x M4 [on corners|edge|line]
rule gravity=1.62m/s2 seed=7 reach=2.1m door_clear=90cm
mate couple drive expect profile sweep boss hole round: other tracks

Targets: a path or a selector.
  path: kitchen/table, table (shortest unique suffix), car//bolt_*, bolts[7], @q3
  selector: <source> [in <path>] [where cond and cond ...]
  source: all things parts uses groups rooms chairs (things of that stem) @q3
          unsupported floating failing warning changed
          <source> on <path> (resting on it) | <source> above <path> (any depth)
  cond: key=value key!=value key>value (< >= <=); keys: name stem kind material
        mass size height width depth area elevation x y z role finding part
        (height = size; elevation = bottom; x y z = centre)
Units are required on every dimensional number: mm cm m km in ft; g kg t lb;
  s ms min h; deg rad turn; m2 m3 l; m/s m/s2 kg/m3 N Nm Pa bar Hz rpm %;
  compounds 7.5deg/frame. Vectors: (1,2,0)m.
  Plain angles are degrees; plain hour is the hour of the day.

Reply: r42 <changes old->new> · N nodes T ms; findings appeared (+FAIL/+WARN, with a
fix) or cleared (-); moved quantities; defaults said once; last line always
`findings: +N FAIL KIND …; now F FAIL W WARN` or `holds: …`.
Errors: ERR CODE Lline verb: expected …; try: <fix> (near: names) — copy the fix.
`suggest:` = a likely value you left out (never applied).
ask defaults <path> | ask outline | ask brief | ask find <selector> | ask changed
"#;

/// GBNF (llama.cpp grammar format; also accepted by XGrammar as EBNF with `root`).
pub const GBNF: &str = r##"root      ::= guard? stmt comment? (sep stmt comment?)* budget? ws
guard     ::= "@r" [0-9]+ " "
budget    ::= " budget=" [0-9]+
sep       ::= ws (";" | "\n") ws
comment   ::= ws "#" [^\n]*
stmt      ::= make | set | put | drop | pattern | fasten | rule | pass | "confirm"
make      ::= "make " path (" : " ("like " path | word) (" " size)? | " " size) (" " (assign | word))* (" for each " selector)?
size      ::= qty (" x " qty){0,2} | num ("x" num){1,2} unit
set       ::= "set " target (" " assign)+
put       ::= "put " target " " rel " " path (" " assign)*
rel       ::= "on" | "in" | "against" | "beside" | "near" | "under" | "centred" | "facing"
drop      ::= "drop " target
pattern   ::= "pattern " path " " ("around " path | "along " path | "grid " int (" x " int){1,2}) (" " assign)*
fasten    ::= "fasten " path " to " path " with " int " x " word (" on " word)?
rule      ::= "rule" (" " assign)+
pass      ::= ("mate" | "couple" | "drive" | "expect" | "profile" | "sweep" | "boss" | "hole" | "round" | "split" | "extrude") " " [^;\n]+
target    ::= path | selector
selector  ::= source (" in " path)? (" where " cond (" and " cond)*)?
source    ::= ("all" | "things" | word | path) ((" on " | " above ") path)? | "@q" int
cond      ::= key op value | flag
op        ::= "=" | "!=" | ">=" | "<=" | ">" | "<"
flag      ::= "unsupported" | "floating" | "failing" | "warning" | "finding" | "changed" | "touched" | "dynamic" | "static"
assign    ::= lenkey eq qty | masskey eq (qty | "auto") | anglekey eq (qty | num) | timekey eq (qty | num)
            | denskey eq qty | "gravity" eq (qty | vector) | numkey eq num | veckey eq vector
            | wordkey eq (word | string) | key ws "~" ws dist
            | "pos+=" vector | ("x" | "y" | "z") "+=" qty | "yaw+=" (qty | num) | "part" eq path
eq        ::= ws "=" ws
lenkey    ::= "width" | "depth" | "height" | "x" | "y" | "z" | "gap" | "r" | "step" | "length" | "reach" | "door_clear" | "contact_tol"
masskey   ::= "mass"
anglekey  ::= "yaw" | "angle"
timekey   ::= "hour"
denskey   ::= "density" | "air"
numkey    ::= "scale" | "friction" | "restitution" | "count" | "seed" | "fps"
veckey    ::= "pos" | "size" | "at"
wordkey   ::= "material" | "role" | "color" | "finish" | "floor" | "label" | "kind" | "note" | "name" | "varied" | "carry"
value     ::= qty | num | vector | dist | range | word | string
range     ::= qty ".." qty
dist      ::= ("normal" | "uniform" | "lognormal") "(" value "," value ")" | "choice(" value ("," value)* ")"
vector    ::= "(" value ("," value)* ")" unit?
qty       ::= num unit
num       ::= "-"? [0-9]+ ("." [0-9]+)? ([eE] "-"? [0-9]+)?
int       ::= [0-9]+
unit      ::= uatom (("/" | "*") uatom)*
uatom     ::= ("mm" | "cm" | "m" | "km" | "um" | "in" | "ft" | "kg" | "g" | "mg" | "t" | "lb" | "s" | "ms" | "min" | "h" | "deg" | "rad" | "turn" | "frame" | "l" | "ml" | "N" | "kN" | "Nm" | "J" | "W" | "Pa" | "kPa" | "MPa" | "bar" | "Hz" | "rpm" | "K" | "%") [1-4]?
key       ::= [a-z_] [a-z_0-9]*
word      ::= [A-Za-z_] [A-Za-z0-9_.\-]*
path      ::= pseg ("/" pseg?)*
pseg      ::= [A-Za-z0-9_.*?\-]+ ("[" int "]")?
string    ::= "\"" [^"]* "\""
ws        ::= [ \t]*
"##;

/// The formal grammar in EBNF (the doc prints it).
pub const EBNF: &str = r##"patch    = [ "@r" int ] stmt { (";" | NL) stmt } [ "budget=" int ] ;
stmt     = make | set | put | drop | pattern | fasten | rule | pass | "confirm" ;
           (* confirm: apply the destructive patch whose dry run was just shown *)
make     = "make" path ( ":" ( archetype | "like" path ) [ size ] | size )   (* a size alone: a box *)
           { word } { arg } [ "for" "each" selector ] { NL INDENT formstmt } ;
size     = qty [ "x" qty [ "x" qty ] ] | number "x" number [ "x" number ] unit ;  (* 40x30x20cm *)
set      = "set" target assign { assign }
         | "set" path "." key ( "=" | "~" ) value { assign } ;     (* dotted form *)
put      = "put" target relation path { arg } ;
relation = "on" | "in" | "against" | "beside" | "near" | "under" | "centred" | "facing" ;
drop     = "drop" target ;
pattern  = "pattern" path ( ("around" | "along") path | "grid" int "x" int [ "x" int ] ) { arg } ;
fasten   = "fasten" path "to" path "with" int "x" word [ "on" word ] { arg } ;
rule     = "rule" assign { assign } ;
pass     = passhead { any token } ;     (* mate couple drive expect profile sweep boss hole round split extrude *)
target   = path | selector ;
selector = source [ ( "on" | "above" ) path ] [ "in" path ] [ "where" cond { "and" cond } ] ;
           (* on: resting on it directly; above: at any depth. Not in put, where on/in relate. *)
cond     = key op value | flag ;
assign   = key "=" value | key "~" dist | relkey "+=" value ;   (* spaces around = are allowed *)
relkey   = "pos" | "x" | "y" | "z" | "yaw" ;     (* += adds to the current value; set only *)
comment  = "#" { any char but NL } ;
arg      = key "=" value ;
value    = qty | number | vector | dist | range | word | string ;
qty      = number unit ;                (* glued: 75cm, 9.81m/s2, 12m2 *)
unit     = atom [ digit ] { ("/" | "*") atom [ digit ] } ;
vector   = "(" value { "," value } ")" [ unit ] ;
dist     = ("normal" | "uniform" | "lognormal") "(" value "," value ")"
         | "choice" "(" value { "," value } ")" ;
range    = value ".." value ;
"##;
