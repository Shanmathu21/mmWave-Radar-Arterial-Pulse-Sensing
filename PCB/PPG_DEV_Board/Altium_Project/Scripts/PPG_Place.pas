{ PPG_Place.pas  -  board + placement (generated - edit design.py, not this file)
  Board 15 x 35 mm, 2 layers, 2 mm corner radius, plated mounting holes 3.1 / 3.3 mm.
  TOP    : LED1 at board centre, D1/D2 photodiodes 5 mm either side (centre-to-centre).
  BOTTOM : U2 under LED1, U1 level shifter, J1 FFC connector (cable from left edge), R/C.
  Board + placement only. Rules preset for routing: 3 mil fan-out, 10 mil tracks, 24/12 mil vias.
  All coordinates are mm from the board's lower-left corner; parts placed by pad-centre.
  Run with PCB_PPG.PcbDoc active: File > Run Script > PlaceBoard }

Const
    X0 = 25.4;       { board lower-left corner, absolute mm }
    Y0 = 25.4;
    W  = 15.0;
    H  = 34.2859;
    RC = 2.0;        { corner radius }
    MH_HOLE = 3.1;   { mounting hole drill }
    MH_DIA  = 3.3;   { mounting pad diameter }
    FAN = 0.0762;    { 3 mil  - U2 fan-out }
    SIG = 0.254;     { 10 mil - everything else }
    POUR_INSET = 0.3;

Var
    Board : IPCB_Board;
    Msg   : String;

Function AX(X : Double) : TCoord;
Begin
    Result := MMsToCoord(X0 + X);
End;

Function AY(Y : Double) : TCoord;
Begin
    Result := MMsToCoord(Y0 + Y);
End;

Function GetNet(Name : String) : IPCB_Net;
Var
    It : IPCB_BoardIterator;
    N  : IPCB_Net;
Begin
    Result := Nil;
    It := Board.BoardIterator_Create;
    It.AddFilter_ObjectSet(MkSet(eNetObject));
    It.AddFilter_LayerSet(AllLayers);
    It.AddFilter_Method(eProcessAll);
    N := It.FirstPCBObject;
    While N <> Nil Do
    Begin
        If N.Name = Name Then
        Begin
            Result := N;
            Break;
        End;
        N := It.NextPCBObject;
    End;
    Board.BoardIterator_Destroy(It);
    If Result = Nil Then Msg := Msg + #13 + '- Net not found: ' + Name;
End;

{ ---- remove old routing, polygons, free pads and Mechanical 1 outline ---- }
{ helpers take a dummy parameter so only the main procedure shows in File > Run Script }
Procedure ClearBoard(Dummy : Integer);
Var
    It   : IPCB_BoardIterator;
    Obj  : IPCB_Primitive;
    L    : TInterfaceList;
    I    : Integer;
Begin
    L := TInterfaceList.Create;
    It := Board.BoardIterator_Create;
    It.AddFilter_ObjectSet(MkSet(eTrackObject, eArcObject, eViaObject, ePolyObject, ePadObject));
    It.AddFilter_LayerSet(MkSet(eTopLayer, eBottomLayer, eMultiLayer, eMechanical1));
    It.AddFilter_Method(eProcessAll);
    Obj := It.FirstPCBObject;
    While Obj <> Nil Do
    Begin
        If (Not Obj.InComponent) And (Not Obj.InPolygon) Then L.Add(Obj);
        Obj := It.NextPCBObject;
    End;
    Board.BoardIterator_Destroy(It);
    For I := 0 To L.Count - 1 Do
        Board.RemovePCBObject(L[I]);
    L.Free;
End;

{ ---- place a component so its pad-bounding-box centre lands on (X, Y) ---- }
Procedure Place(RefDes : String; X, Y, Rot : Double; OnBottom : Boolean);
Var
    Comp : IPCB_Component;
    GI   : IPCB_GroupIterator;
    Pad  : IPCB_Pad;
    MinX, MaxX, MinY, MaxY : TCoord;
    Pass : Integer;
Begin
    Comp := Board.GetPcbComponentByRefDes(RefDes);
    If (Comp = Nil) And (RefDes = 'J1') Then Comp := Board.GetPcbComponentByRefDes('J?');
    If Comp = Nil Then
    Begin
        Msg := Msg + #13 + '- Component not found: ' + RefDes;
        Exit;
    End;
    PCBServer.SendMessageToRobots(Comp.I_ObjectAddress, c_Broadcast, PCBM_BeginModify, c_NoEventData);
    If OnBottom Then Comp.Layer := eBottomLayer Else Comp.Layer := eTopLayer;
    Comp.Rotation := Rot;

  For Pass := 1 To 3 Do       { repeat: pad positions can lag one move behind }
  Begin
    MinX := 2147483647; MinY := 2147483647;
    MaxX := -2147483647; MaxY := -2147483647;
    GI := Comp.GroupIterator_Create;
    GI.AddFilter_ObjectSet(MkSet(ePadObject));
    Pad := GI.FirstPCBObject;
    While Pad <> Nil Do
    Begin
        If Pad.X < MinX Then MinX := Pad.X;
        If Pad.X > MaxX Then MaxX := Pad.X;
        If Pad.Y < MinY Then MinY := Pad.Y;
        If Pad.Y > MaxY Then MaxY := Pad.Y;
        Pad := GI.NextPCBObject;
    End;
    Comp.GroupIterator_Destroy(GI);
    Comp.MoveByXY(AX(X) - (MinX + MaxX) Div 2, AY(Y) - (MinY + MaxY) Div 2);
  End;
    PCBServer.SendMessageToRobots(Comp.I_ObjectAddress, c_Broadcast, PCBM_EndModify, c_NoEventData);
End;

{ ---- rounded-rectangle contour (board outline and pours) ---- }
Function Seg(Kind : Integer; X, Y, CX, CY, R, A1, A2 : Double) : TPolySegment;
Begin
    Result := TPolySegment;
    Result.Kind := Kind;
    Result.vx := AX(X);
    Result.vy := AY(Y);
    If Kind = ePolySegmentArc Then
    Begin
        Result.cx := AX(CX);
        Result.cy := AY(CY);
        Result.Radius := MMsToCoord(R);
        Result.Angle1 := A1;
        Result.Angle2 := A2;
    End;
End;

{ fills Segments[0..7] of a board outline or polygon with a rectangle inset by I, corner radius RC - I }
Procedure RoundRect(P : IPCB_Polygon; I : Double);
Var
    R : Double;
Begin
    R := RC - I;
    P.PointCount := 8;
    P.Segments[0] := Seg(ePolySegmentLine, RC, I, 0, 0, 0, 0, 0);
    P.Segments[1] := Seg(ePolySegmentArc,  W - RC, I,      W - RC, RC,     R, 270, 360);
    P.Segments[2] := Seg(ePolySegmentLine, W - I, RC, 0, 0, 0, 0, 0);
    P.Segments[3] := Seg(ePolySegmentArc,  W - I, H - RC,  W - RC, H - RC, R, 0,   90);
    P.Segments[4] := Seg(ePolySegmentLine, W - RC, H - I, 0, 0, 0, 0, 0);
    P.Segments[5] := Seg(ePolySegmentArc,  RC, H - I,      RC,     H - RC, R, 90,  180);
    P.Segments[6] := Seg(ePolySegmentLine, I, H - RC, 0, 0, 0, 0, 0);
    P.Segments[7] := Seg(ePolySegmentArc,  I, RC,          RC,     RC,     R, 180, 270);
End;

Procedure SetBoardOutline(Dummy : Integer);
Var
    O : IPCB_BoardOutline;
Begin
    O := Board.BoardOutline;
    PCBServer.SendMessageToRobots(O.I_ObjectAddress, c_Broadcast, PCBM_BeginModify, c_NoEventData);
    RoundRect(O, 0);
    O.Invalidate;
    O.Rebuild;
    O.Validate;
    PCBServer.SendMessageToRobots(O.I_ObjectAddress, c_Broadcast, PCBM_EndModify, c_NoEventData);
End;

{ same outline on Mechanical 1 (fab drawing / fallback for Board Shape > Define from selected objects) }
Procedure MechLine(X1, Y1, X2, Y2 : Double);
Var
    T : IPCB_Track;
Begin
    T := PCBServer.PCBObjectFactory(eTrackObject, eNoDimension, eCreate_Default);
    T.Layer := eMechanical1;
    T.X1 := AX(X1); T.Y1 := AY(Y1);
    T.X2 := AX(X2); T.Y2 := AY(Y2);
    T.Width := MMsToCoord(0.1);
    Board.AddPCBObject(T);
End;

Procedure MechArc(CX, CY, A1, A2 : Double);
Var
    A : IPCB_Arc;
Begin
    A := PCBServer.PCBObjectFactory(eArcObject, eNoDimension, eCreate_Default);
    A.Layer := eMechanical1;
    A.XCenter := AX(CX); A.YCenter := AY(CY);
    A.Radius := MMsToCoord(RC);
    A.StartAngle := A1; A.EndAngle := A2;
    A.LineWidth := MMsToCoord(0.1);
    Board.AddPCBObject(A);
End;

Procedure DrawMechOutline(Dummy : Integer);
Begin
    MechLine(RC, 0, W - RC, 0);
    MechLine(W, RC, W, H - RC);
    MechLine(W - RC, H, RC, H);
    MechLine(0, H - RC, 0, RC);
    MechArc(W - RC, RC,     270, 360);
    MechArc(W - RC, H - RC, 0,   90);
    MechArc(RC,     H - RC, 90,  180);
    MechArc(RC,     RC,     180, 270);
End;

{ ---- mounting hole (plated) ---- }
Procedure AddHole(Name : String; X, Y : Double);
Var
    P : IPCB_Pad;
Begin
    P := PCBServer.PCBObjectFactory(ePadObject, eNoDimension, eCreate_Default);
    P.Mode := ePadMode_Simple;
    P.Layer := eMultiLayer;
    P.X := AX(X);
    P.Y := AY(Y);
    P.TopShape := eRounded;
    P.TopXSize := MMsToCoord(MH_DIA);
    P.TopYSize := MMsToCoord(MH_DIA);
    P.HoleSize := MMsToCoord(MH_HOLE);
    P.Plated := True;
    P.Name := Name;
    P.Net := GetNet('GND');
    Board.AddPCBObject(P);
End;

{ ---- copper ---- }
Procedure Trk(Layer : TLayer; NetName : String; Wd, X1, Y1, X2, Y2 : Double);
Var
    T : IPCB_Track;
    N : IPCB_Net;
Begin
    T := PCBServer.PCBObjectFactory(eTrackObject, eNoDimension, eCreate_Default);
    T.Layer := Layer;
    T.X1 := AX(X1); T.Y1 := AY(Y1);
    T.X2 := AX(X2); T.Y2 := AY(Y2);
    T.Width := MMsToCoord(Wd);
    N := GetNet(NetName);
    If N <> Nil Then T.Net := N;
    Board.AddPCBObject(T);
End;

Procedure Via(NetName : String; X, Y : Double);
Var
    V : IPCB_Via;
    N : IPCB_Net;
Begin
    V := PCBServer.PCBObjectFactory(eViaObject, eNoDimension, eCreate_Default);
    V.X := AX(X);
    V.Y := AY(Y);
    V.LowLayer := eTopLayer;
    V.HighLayer := eBottomLayer;
    V.Size := MilsToCoord(24);
    V.HoleSize := MilsToCoord(12);
    Try
        V.IsTenting_Top := True;
        V.IsTenting_Bottom := True;
    Except
        Msg := Msg + #13 + '- Via tenting not set by script: Properties > Solder Mask Expansion > Tented (top & bottom).';
    End;
    N := GetNet(NetName);
    If N <> Nil Then V.Net := N;
    Board.AddPCBObject(V);
End;

Procedure AddPour(Layer : TLayer; Name : String);
Var
    P : IPCB_Polygon;
Begin
    P := PCBServer.PCBObjectFactory(ePolyObject, eNoDimension, eCreate_Default);
    P.Layer := Layer;
    P.Name := Name;
    P.PolyHatchStyle := ePolySolid;
    P.PourOver := ePolygonPourOver_SameNet;
    P.RemoveDead := True;
    P.Net := GetNet('GND');
    RoundRect(P, POUR_INSET);
    Board.AddPCBObject(P);
    P.Rebuild;
End;

{ ---- design rules ---- }
Procedure AddClearanceRule(Name, Scope : String; Gap : TCoord; Prio : Integer);
Var
    R : IPCB_ClearanceConstraint;
Begin
    R := PCBServer.PCBRuleFactory(eRule_Clearance);
    R.Name := Name;
    R.Scope1Expression := Scope;
    R.Scope2Expression := 'All';
    R.Gap := Gap;
    Board.AddPCBObject(R);
    R.Priority := Prio;
End;

Procedure SetRules(Dummy : Integer);
Var
    It : IPCB_BoardIterator;
    R  : IPCB_Rule;
    L  : TInterfaceList;
    I  : Integer;
Begin
    L := TInterfaceList.Create;
    It := Board.BoardIterator_Create;
    It.AddFilter_ObjectSet(MkSet(eRuleObject));
    It.AddFilter_LayerSet(AllLayers);
    It.AddFilter_Method(eProcessAll);
    R := It.FirstPCBObject;
    While R <> Nil Do
    Begin
        If (R.Name = 'PPG_Polygon') Or (R.Name = 'PPG_U2_Escape') Then L.Add(R)
        Else If R.RuleKind = eRule_MaxMinWidth Then
        Begin
            R.MinWidth[eTopLayer]        := MilsToCoord(3);
            R.MinWidth[eBottomLayer]     := MilsToCoord(3);
            R.FavoredWidth[eTopLayer]    := MilsToCoord(10);
            R.FavoredWidth[eBottomLayer] := MilsToCoord(10);
            R.MaxWidth[eTopLayer]        := MilsToCoord(30);
            R.MaxWidth[eBottomLayer]     := MilsToCoord(30);
        End
        Else If R.RuleKind = eRule_RoutingViaStyle Then
        Begin
            R.MinWidth          := MilsToCoord(24);
            R.PreferedWidth     := MilsToCoord(24);
            R.MaxWidth          := MilsToCoord(24);
            R.MinHoleWidth      := MilsToCoord(12);
            R.PreferedHoleWidth := MilsToCoord(12);
            R.MaxHoleWidth      := MilsToCoord(12);
        End
        Else If (R.RuleKind = eRule_Clearance) And (R.Scope1Expression = 'All') And (R.Scope2Expression = 'All') Then
            R.Gap := MilsToCoord(5);
        R := It.NextPCBObject;
    End;
    Board.BoardIterator_Destroy(It);
    For I := 0 To L.Count - 1 Do
        Board.RemovePCBObject(L[I]);
    L.Free;

    AddClearanceRule('PPG_Polygon',   'IsPolygon',          MMsToCoord(0.25), 1);
    AddClearanceRule('PPG_U2_Escape', 'InComponent(''U2'')', MMsToCoord(0.03), 2);
End;

Procedure Placement(Dummy : Integer);
Begin
    Place('LED1', 7.5, 17.1429, 0, False);
    Place('D1', 7.5, 12.1429, 180, False);
    Place('D2', 7.5, 22.1429, 180, False);
    Place('U2', 7.5, 17.1429, 270, True);
    Place('C3', 8.05, 19.5429, 0, True);
    Place('C4', 4.3, 17.9429, 90, True);
    Place('C1', 5.6, 13.9429, 270, True);
    Place('C2', 3, 15.6429, 90, True);
    Place('R3', 2.6, 20.5429, 180, True);
    Place('U1', 8.3, 7.1429, 180, True);
    Place('J1', 2.1, 7.3929, 90, True);
    Place('C5', 5.1, 10.4929, 90, True);
    Place('C6', 6.5, 10.5429, 90, True);
    Place('R2', 11.65, 10.9429, 0, True);
    Place('R1', 12.35, 12.4429, 0, True);
End;

Procedure PlaceBoard;
Begin
    Board := PCBServer.GetCurrentPCBBoard;
    If Board = Nil Then
    Begin
        ShowMessage('Click inside PCB_PPG.PcbDoc first, then run again.');
        Exit;
    End;
    Msg := '';

    PCBServer.PreProcess;

    ClearBoard(0);
    Try
        SetBoardOutline(0);
    Except
        Msg := Msg + #13 + '- Board shape not changed: select the Mechanical 1 outline, then Design > Board Shape > Define from selected objects.';
    End;
    DrawMechOutline(0);
    AddHole('MH1', W / 2, 3.0);
    AddHole('MH2', W / 2, H - 3.0);

    Placement(0);

    Try
        SetRules(0);
    Except
        Msg := Msg + #13 + '- Rules not fully set: Width 3/10/30 mil, Via 24/12 mil, Clearance 5 mil, IsPolygon 0.25 mm, InComponent(''U2'') 0.03 mm.';
    End;


    PCBServer.PostProcess;
    Board.ViewManager_FullUpdate;
    ShowMessage('Board outline, mounting holes and placement done. Ready for routing.' + Msg);
End;
